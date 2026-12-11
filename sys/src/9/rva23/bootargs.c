/*
 * boot-time configuration from the DTB passed in by SBI.
 *
 * The previous-stage firmware (OpenSBI under qemu, U-Boot/OpenSBI on hardware)
 * passes us hartid in a0 and a pointer to a flattened device tree in a1.
 * l.s stashes that pointer in `dtbphys`.  We scan the DTB's /chosen/bootargs
 * property for a plan9.ini-style "key=value key=value ..." string and stuff
 * each pair into conf[].  bootrc and friends then see them as ordinary kernel
 * env via getconf()/setconfenv().
 */
#include "u.h"
#include "../port/lib.h"
#include "mem.h"
#include "dat.h"
#include "fns.h"

#define	MAXCONF		64

/*
 * Written by _start in l.s with the DTB physical address passed in a1.
 * Initialized non-zero so the linker places it in .data, not .bss :
 * otherwise main()'s `memset(edata, 0, end-edata)` would wipe the value
 * after _start has already written it.  -1 as uintptr is also a sentinel
 * bootargsinit() uses to detect "_start never wrote anything here".
 */
uintptr dtbphys = -1;

static char *confname[MAXCONF];
static char *confval[MAXCONF];
static int nconf;
static int bootargs_set = 0;
static int preloadedini = 0;
char *bootconf;			/* BOOTARGS; see mem.h */

/*
 * Per-UART information harvested from the DTB.  Filled in by devtreeprop()
 * as it walks uart-like nodes (serial@..., uart@..., r_uart...).
 * After the whole DTB is parsed, applyaliases() correlates them with the
 * /aliases section, so serial0 is eia0, etc., and resolvedtbconsole()
 * picks the entry referenced by /chosen/stdout-path.
 */
#define MAXDTBUARTS 16
#define MAXDTBETHERS 4
#define MAXDTBUFS 2

static Dtbuart dtbuarts[MAXDTBUARTS];
static int ndtbuarts;
static Dtbether dtbethers[MAXDTBETHERS];
static int ndtbethers;
/*
 * Per-UFS-controller information, same idea as Dtbether but for the
 * K3's UFS host controller.  Unlike ether, there's no APMU/MAC-address
 * vendor cruft to track -- just where the two register blocks and the
 * irq are.  See K3 UM ch.9.7.5: UFSHC registers at one base, and a
 * separate UFS_MNG (MPHY reset/power-up) block that in practice sits
 * 0x1B00 into the same window, but we don't assume that -- if the DTB
 * gives a second reg entry we use it, otherwise we fall back to the
 * fixed offset from the manual.
 *
 * struct Dtbufs itself now lives in dat.h, next to Dtbether/Dtbuart
 * (moved there so sdufs.c can see it too -- it used to be declared
 * locally here, which only worked for this file).
 */
#define UfsMngOff 0x1B00	/* K3 UM: MNG base - UFSHC base, used as
				 * fallback when the DTB reg property only
				 * has one address/size pair. Must match the
				 * enum of the same name in sdufs.c. */
static Dtbufs dtbufss[MAXDTBUFS];
static int ndtbufs;

#define MAXDTBNODES 384
static Dtbnode dtbnodes[MAXDTBNODES];
static int ndtbnodes;
static Dtbnode dtbcur;			/* node being parsed */

static uchar *chosen, *echosen;		/* /chosen's properties in the blob */

/*
 * each node's interrupts and the interrupt-parent it has or
 * inherits, decoded once the APLIC is known
 */
typedef struct Dtbirq Dtbirq;
struct Dtbirq {
	u32int	parent;
	u32int	cell[8];
	int	ncell;
};
static Dtbirq dtbirqs[MAXDTBNODES];
static int ndtbirqs;
static Dtbirq dtbcurirq;		/* of the node being parsed */
static uchar irqsense[1024];		/* APLIC source -> IRQ_TYPE flags */
static char dtbalias[MAXDTBUARTS][64];	/* serial<N> -> DT node path */
static char dtbethalias[MAXDTBETHERS][64]; /* ethernet<N> -> DT node path */
static char dtbstdout[64];

/*
 * Memory map properties of the node being parsed; see dtbmemnode.
 * reg and alloc-ranges have two address and two size cells, as on
 * every board we run on.
 */
static struct {
	uchar	*reg;
	int	reglen;
	uchar	*alloc;		/* alloc-ranges */
	int	alloclen;
	int	nomap;
	uchar	*dma;		/* dma-ranges */
	int	dmalen;
	int	acells;		/* #address-cells */
	int	scells;		/* #size-cells */
} dtbmem;
static uvlong dmalimit = ~0ULL;

static int dtbhasplic_;			/* root interrupt controller is a PLIC */
static char dtbrootcompat[128];		/* root "compatible": NUL-separated list */
static int dtbrootcompatlen;
static uvlong fbrbase, fbrsize;		/* firmware framebuffer reservation */
static char dtbrootmodel[96];		/* root "model" */

/*
 * Interrupt-controller node candidates harvested during the DTB walk.
 * Properties of a node can appear in any order, and the property we
 * use to recognise a PLIC ("compatible" = "riscv,plic*") may show up
 * before or after the "reg" we want to read; so we cache reg for any
 * node whose name shape is "interrupt-controller@..." or "plic@..."
 * and resolve the PLIC at end-of-parse.
 *
 * AIA SoCs (K3, qemu-virt with aia=) describe up to four such nodes:
 * an APLIC domain and an IMSIC per privilege level.  The extra fields
 * cached here let finishdtbintc() pick the S-level pair: the S IMSIC
 * is the one raising cause 9 (supervisor external) in its
 * interrupts-extended, and the S APLIC is the domain whose msi-parent
 * phandle points at that IMSIC (or, direct-delivery domains, the one
 * raising cause 9 itself).
 */
#define MAXDTBINTC 8
typedef struct Dtbintc Dtbintc;
struct Dtbintc {
	char	path[64];
	char	compatible[64];	/* NUL-separated list */
	int	compatlen;
	uvlong	base;
	uvlong	size;
	u32int	phandle;
	u32int	msiparent;	/* phandle of the IMSIC this APLIC sends MSIs to */
	u32int	nsrc;		/* riscv,ndev (PLIC) / riscv,num-sources (APLIC) / riscv,num-ids (IMSIC) */
	int	haschildren;	/* has riscv,children: an M-level APLIC domain */
	int	extcause;	/* local cause from interrupts-extended; 9 = S external */
	u32int	ext[2*128];	/* interrupts-extended: <cpu-intc cause> per context */
	int	next;		/* cells in ext */
	int	ok;		/* status = "okay" (firmware may disable M-level nodes) */
};
static Dtbintc dtbintc[MAXDTBINTC];
static int ndtbintc;
static char dtbplicpath[64];		/* path of the node whose compatible = riscv,plic* */

/* each hart's cpu interrupt controller, to read the PLIC's contexts */
typedef struct Cpuintc Cpuintc;
struct Cpuintc {
	u32int	hart;
	u32int	phandle;
};
static Cpuintc cpuintc[64];
static int ncpuintc;
static u32int dtbcurhart;		/* reg of the /cpus/cpu@ node being parsed */

int
dtbnuart(void)
{
	return ndtbuarts;
}

Dtbuart*
dtbuart(int i)
{
	if(i < 0 || i >= ndtbuarts)
		return nil;
	return &dtbuarts[i];
}

int
dtbhasplic(void)
{
	return dtbhasplic_;
}

int
dtbnether(void)
{
	return ndtbethers;
}

int
dtbnufs(void)
{
	return ndtbufs;
}

Dtbufs*
dtbufs(int i)
{
	if(i < 0 || i >= ndtbufs)
		return nil;
	return &dtbufss[i];
}

/*
 * Match the root node's compatible list against a prefix.  The list is
 * NUL-separated strings, most specific first; "spacemit,k1" matches
 * both "spacemit,k1" and the "spacemit,k1x" some device trees use,
 * and nothing on any other SoC.  K1-only drivers gate on this instead
 * of probing their MMIO, which faults (qemu) or wedges the bus (other
 * SoCs) when the device isn't there.
 */
int
dtbsocmatch(char *prefix)
{
	char *c;
	int rem, n, sl;

	n = strlen(prefix);
	for(c = dtbrootcompat, rem = dtbrootcompatlen; rem > 0; c += sl, rem -= sl){
		if(strncmp(c, prefix, n) == 0)
			return 1;
		sl = strlen(c) + 1;
	}
	return 0;
}

/*
 * Boards sharing a compatible string (the CoM260 module is used on more
 * than one carrier) are told apart by the root "model" instead.
 */
int
dtbmodelmatch(char *s)
{
	return dtbrootmodel[0] != 0 && strstr(dtbrootmodel, s) != nil;
}

/* for cpuidprint: the root model, else the first root compatible */
char*
dtbname(void)
{
	if(dtbrootmodel[0] != 0)
		return dtbrootmodel;
	if(dtbrootcompat[0] != 0)
		return dtbrootcompat;
	return "RISC-V (dtb has no model - FIX IT!)";
}

Dtbether*
dtbether(int i)
{
	if(i < 0 || i >= ndtbethers)
		return nil;
	return &dtbethers[i];
}

static int
findconf(char *k)
{
	int i;

	for(i = 0; i < nconf; i++)
		if(cistrcmp(confname[i], k) == 0)
			return i;
	return -1;
}

static void
addconf(char *k, char *v)
{
	int i;

	i = findconf(k);
	if(i < 0){
		if(nconf >= MAXCONF)
			return;
		i = nconf++;
		confname[i] = k;
	}
	confval[i] = v;
}

/*
 * parse a plan9.ini-style buffer into conf[].  cmdline == 1 means
 * "tokenize on whitespace" (the DTB /chosen/bootargs flavor);
 * cmdline == 0 means "one key=value per line" (an embedded plan9.ini).
 */
static void
plan9iniinit(char *s, int cmdline)
{
	char *toks[MAXCONF];
	int i, c, n;
	char *v;

	if((c = *s) < ' ' || c >= 0x80)
		return;
	if(cmdline)
		n = tokenize(s, toks, MAXCONF);
	else
		n = getfields(s, toks, MAXCONF, 1, "\n");
	for(i = 0; i < n; i++){
		if(toks[i][0] == '#')
			continue;
		v = strchr(toks[i], '=');
		if(v == nil)
			continue;
		*v++ = '\0';
		addconf(toks[i], v);
	}
}

typedef struct Devtree Devtree;
struct Devtree
{
	uchar	*base;
	uchar	*end;
	char	*stab;
	char	path[1024];
};

enum {
	DtHeader	= 0xd00dfeed,
	DtBeginNode	= 1,
	DtEndNode	= 2,
	DtProp		= 3,
	DtNop		= 4,
	DtEnd		= 9,
};

static u32int
beget4(uchar *p)
{
	return (u32int)p[0]<<24 | (u32int)p[1]<<16 | (u32int)p[2]<<8 | (u32int)p[3];
}

/*
 * The block of DRAM the firmware left its framebuffer in, from
 * reserved-memory/framebuffer@<addr>.  u-boot adds this node when it
 * brings the display up; it is not in the DTB on 9fat.  The memory map
 * keeps the page allocator out of it, and screen.c checks *fbaddr
 * against it.
 */
int
dtbframebuffer(uvlong *base, uvlong *size)
{
	if(fbrsize == 0)
		return -1;
	*base = fbrbase;
	*size = fbrsize;
	return 0;
}

/* the live blob, for #P/dtb: the loader adds nodes the file on 9fat lacks */
long
dtbblob(uchar **pp)
{
	uchar *p;

	if(dtbphys == 0 || dtbphys == (uintptr)-1)
		return -1;
	p = (uchar*)dtbphys;
	if(beget4(p) != DtHeader)
		return -1;
	*pp = p;
	return beget4(p+4);
}

static int
isuartnode(char *path)
{
	char *base;

	base = strrchr(path, '/');
	if(base == nil)
		return 0;
	base++;
	return strncmp(base, "serial@", 7) == 0
	    || strncmp(base, "uart@", 5) == 0
	    || strncmp(base, "r_uart", 6) == 0;
}

static int
isethernetnode(char *path)
{
	char *base;

	base = strrchr(path, '/');
	if(base == nil)
		return 0;
	base++;
	/* A grandchild like mdio-bus/phy@0 must NOT match. */
	return strncmp(base, "ethernet@", 9) == 0;
}

static int
isufsnode(char *path)
{
	char *base;

	base = strrchr(path, '/');
	if(base == nil)
		return 0;
	base++;
	/* the K3 device tree names it "ufshc: ufshc@0xc0e00000". */
	return strncmp(base, "ufshc@", 6) == 0;
}

static int
isintcnode(char *path)
{
	char *base;

	base = strrchr(path, '/');
	if(base == nil)
		return 0;
	base++;
	/*
	 * On K1 the PLIC node is named interrupt-controller@<addr>;
	 * other RISC-V boards prefer plic@<addr>, and AIA trees may
	 * name their nodes after the block.  Accept all of them.
	 * The per-cpu "interrupt-controller" nodes have no unit
	 * address, so the '@' keeps them out.
	 */
	return strncmp(base, "interrupt-controller@", 21) == 0
	    || strncmp(base, "plic@", 5) == 0
	    || strncmp(base, "aplic@", 6) == 0
	    || strncmp(base, "imsic", 5) == 0;
}

static Dtbintc*
findorallocintc(char *path)
{
	int i, n;
	Dtbintc *ic;

	for(i = 0; i < ndtbintc; i++)
		if(strcmp(dtbintc[i].path, path) == 0)
			return &dtbintc[i];
	if(ndtbintc >= MAXDTBINTC)
		return nil;
	ic = &dtbintc[ndtbintc++];
	memset(ic, 0, sizeof(*ic));
	n = strlen(path);
	if(n >= (int)sizeof(ic->path))
		n = sizeof(ic->path) - 1;
	memmove(ic->path, path, n);
	ic->path[n] = 0;
	ic->extcause = -1;
	ic->ok = 1;		/* per DT spec §2.3.4, absent status = enabled */
	return ic;
}

static int
intccompat(Dtbintc *ic, char *what)
{
	char *c;
	int rem, n, sl;

	n = strlen(what);
	for(c = ic->compatible, rem = ic->compatlen; rem > 0; c += sl, rem -= sl){
		if(strncmp(c, what, n) == 0)
			return 1;
		sl = strlen(c) + 1;
	}
	return 0;
}

static Dtbether*
findorallocether(char *path)
{
	int i, n;
	Dtbether *e;

	for(i = 0; i < ndtbethers; i++)
		if(strcmp(dtbethers[i].path, path) == 0)
			return &dtbethers[i];
	if(ndtbethers >= MAXDTBETHERS)
		return nil;
	e = &dtbethers[ndtbethers++];
	memset(e, 0, sizeof(*e));
	n = strlen(path);
	if(n >= (int)sizeof(e->path))
		n = sizeof(e->path) - 1;
	memmove(e->path, path, n);
	e->path[n] = 0;
	e->irq = -1;
	e->aliasidx = -1;
	e->ok = 1;		/* per DT spec sec. 2.3.4, absent status = enabled */
	e->txphase = -1;
	e->rxphase = -1;
	e->rstpin = -1;
	e->rstactive = 0;
	return e;
}

static Dtbufs*
findorallocufs(char *path)
{
	int i, n;
	Dtbufs *u;

	for(i = 0; i < ndtbufs; i++)
		if(strcmp(dtbufss[i].path, path) == 0)
			return &dtbufss[i];
	if(ndtbufs >= MAXDTBUFS)
		return nil;
	u = &dtbufss[ndtbufs++];
	memset(u, 0, sizeof(*u));
	n = strlen(path);
	if(n >= (int)sizeof(u->path))
		n = sizeof(u->path) - 1;
	memmove(u->path, path, n);
	u->path[n] = 0;
	u->irq = -1;
	u->ok = 1;		/* per DT spec sec. 2.3.4, absent status = enabled */
	return u;
}

static Dtbuart*
findorallocuart(char *path)
{
	int i, n;
	Dtbuart *u;

	for(i = 0; i < ndtbuarts; i++)
		if(strcmp(dtbuarts[i].path, path) == 0)
			return &dtbuarts[i];
	if(ndtbuarts >= MAXDTBUARTS)
		return nil;
	u = &dtbuarts[ndtbuarts++];
	memset(u, 0, sizeof(*u));
	n = strlen(path);
	if(n >= (int)sizeof(u->path))
		n = sizeof(u->path) - 1;
	memmove(u->path, path, n);
	u->path[n] = 0;
	u->irq = -1;
	u->regshift = 0;	/* ns16550 binding default; PXA/DW APB set reg-shift=<2> */
	u->aliasidx = -1;
	u->ok = 1;		/* per DT spec, absent status = enabled */
	return u;
}

/* does the NUL-separated list have an entry starting with s? */
int
dtblisthas(char *list, int len, char *s)
{
	char *e;
	int n;

	n = strlen(s);
	for(e = list+len; list < e; list += strlen(list)+1)
		if(strncmp(list, s, n) == 0)
			return 1;
	return 0;
}

/*
 * the first node, in DT order, with a compatible starting with
 * compat and, unless base is 0, registers at base; nil if none.
 * The caller checks ok.
 */
Dtbnode*
dtbfind(char *compat, uvlong base)
{
	Dtbnode *n;

	for(n = dtbnodes; n < dtbnodes+ndtbnodes; n++)
		if(dtblisthas(n->compatible, n->compatlen, compat)
		&& (base == 0 || n->base == base))
			return n;
	return nil;
}

/*
 * A node with registers at base and a phy-names entry starting with
 * phy.  The vendor device trees name the same DWC3 wrapper
 * spacemit,k1-x-dwc3 in one place and spacemit,k3-dwc3 in another, so
 * the USB drivers identify the controller by address and PHY instead.
 */
Dtbnode*
dtbfindbase(uvlong base, char *phy)
{
	Dtbnode *n;

	for(n = dtbnodes; n < dtbnodes+ndtbnodes; n++)
		if(n->base == base
		&& dtblisthas(n->phynames, n->phynameslen, phy))
			return n;
	return nil;
}

static void
dtbstrs(char *d, int dlen, int *np, void *val, int len)
{
	if(len >= dlen)
		len = dlen-1;
	memmove(d, val, len);
	d[len] = 0;
	*np = len;
}

static void
dtbnodeprop(char *key, uchar *p, int len)
{
	Dtbnode *n;

	n = &dtbcur;
	if(strcmp(key, "compatible") == 0)
		dtbstrs(n->compatible, sizeof n->compatible, &n->compatlen, p, len);
	else if(strcmp(key, "phy-names") == 0)
		dtbstrs(n->phynames, sizeof n->phynames, &n->phynameslen, p, len);
	else if(strcmp(key, "status") == 0)
		n->ok = len >= 5 && strcmp((char*)p, "okay") == 0;
	else if(strcmp(key, "interrupt-parent") == 0 && len == 4)
		dtbcurirq.parent = beget4(p);
	else if(strcmp(key, "interrupts") == 0){
		for(dtbcurirq.ncell = 0; dtbcurirq.ncell < nelem(dtbcurirq.cell)
		&& dtbcurirq.ncell*4+4 <= len; dtbcurirq.ncell++)
			dtbcurirq.cell[dtbcurirq.ncell] = beget4(p + 4*dtbcurirq.ncell);
	}
	else if(strcmp(key, "ranges") == 0 && len <= sizeof n->ranges){
		memmove(n->ranges, p, len);
		n->rangeslen = len;
	}
	else if(strcmp(key, "reg") == 0){
		/* #address-cells and #size-cells both 2, or both 1 */
		if(len >= 16){
			n->base = (uvlong)beget4(p)<<32 | beget4(p+4);
			n->size = (uvlong)beget4(p+8)<<32 | beget4(p+12);
		}else if(len == 8){
			n->base = beget4(p);
			n->size = beget4(p+4);
		}
	}
}

static void
dtbmemprop(char *key, uchar *p, int len)
{
	if(strcmp(key, "reg") == 0){
		dtbmem.reg = p;
		dtbmem.reglen = len;
	}else if(strcmp(key, "alloc-ranges") == 0){
		dtbmem.alloc = p;
		dtbmem.alloclen = len;
	}else if(strcmp(key, "no-map") == 0)
		dtbmem.nomap = 1;
	else if(strcmp(key, "dma-ranges") == 0){
		dtbmem.dma = p;
		dtbmem.dmalen = len;
	}else if(strcmp(key, "#address-cells") == 0 && len == 4)
		dtbmem.acells = beget4(p);
	else if(strcmp(key, "#size-cells") == 0 && len == 4)
		dtbmem.scells = beget4(p);
}

/* add the <base size> pairs of a reg or alloc-ranges to the memory map */
static void
dtbmemmap(uchar *p, int len, ulong type)
{
	for(; len >= 16; len -= 16, p += 16)
		memmapadd((uvlong)beget4(p)<<32 | beget4(p+4),
			(uvlong)beget4(p+8)<<32 | beget4(p+12), type);
}

/*
 * The header's memory reservation block, <address size> pairs
 * ending with a zero pair, such as a loader's entries for the DTB
 * itself and an initrd.
 */
static void
dtbmemrsv(uchar *p, uchar *e)
{
	uchar *q;

	for(q = p; q+16 <= e; q += 16)
		if((beget4(q) | beget4(q+4) | beget4(q+8) | beget4(q+12)) == 0)
			break;
	dtbmemmap(p, q - p, MemReserved);
}

/*
 * Drivers give devices physical addresses, so DMA reaches only the
 * 1:1 windows of a dma-ranges property: lower the limit to the end
 * of the one holding the kernel.  Entries are <bus cpu size>, two
 * cells each.
 */
static void
dtbdmaranges(uchar *p, int len)
{
	uvlong b, a, e;

	for(; len >= 24; len -= 24, p += 24){
		b = (uvlong)beget4(p)<<32 | beget4(p+4);
		a = (uvlong)beget4(p+8)<<32 | beget4(p+12);
		e = b + ((uvlong)beget4(p+16)<<32 | beget4(p+20));
		if(b == a && b <= VDRAM && VDRAM < e && e < dmalimit)
			dmalimit = e;
	}
}

/* RAM at or above this is out of DMA reach; ~0 if all is in reach */
uvlong
dtbdmalimit(void)
{
	return dmalimit;
}

/*
 * At the end of a node's properties.  RAM is the reg of the
 * /memory nodes, MemDT until meminit knows whether *e820 replaces
 * it.  Reserved are the fixed regions of /reserved-memory
 * and its pools that must not be mapped (no-map), such as firmware
 * and uncached aliases of RAM.  Plan 9 allocates no pools for their
 * drivers, so the other pools are RAM to it.  Disabled nodes don't
 * count.
 */
static void
dtbmemnode(char *path)
{
	if(dtbcur.ok){
		if(strncmp(path, "/reserved-memory/", 17) == 0){
			dtbmemmap(dtbmem.reg, dtbmem.reglen, MemReserved);
			if(dtbmem.nomap)
				dtbmemmap(dtbmem.alloc, dtbmem.alloclen, MemReserved);
		}else if(strcmp(path, "/memory") == 0 || strncmp(path, "/memory@", 8) == 0)
			dtbmemmap(dtbmem.reg, dtbmem.reglen, MemDT);
		if(dtbmem.acells == 2 && dtbmem.scells == 2)
			dtbdmaranges(dtbmem.dma, dtbmem.dmalen);
	}
	memset(&dtbmem, 0, sizeof dtbmem);
}

static void
devtreeprop(char *path, char *key, void *val, int len)
{
	uchar *p = val;

	dtbnodeprop(key, p, len);
	dtbmemprop(key, p, len);

	if(path[0] == 0 && strcmp(key, "compatible") == 0){
		/* root node: says which SoC/board this tree describes */
		dtbrootcompatlen = len;
		if(dtbrootcompatlen > (int)sizeof(dtbrootcompat) - 1)
			dtbrootcompatlen = sizeof(dtbrootcompat) - 1;
		memmove(dtbrootcompat, val, dtbrootcompatlen);
		dtbrootcompat[dtbrootcompatlen] = 0;
		return;
	}
	if(path[0] == 0 && strcmp(key, "model") == 0){
		int n = len;

		if(n > (int)sizeof(dtbrootmodel) - 1)
			n = sizeof(dtbrootmodel) - 1;
		memmove(dtbrootmodel, val, n);
		dtbrootmodel[n] = 0;
		return;
	}
	if(strncmp(path, "/reserved-memory/framebuffer@", 29) == 0
	   && strcmp(key, "reg") == 0 && len == 16){
		fbrbase = (uvlong)beget4(p)<<32 | beget4(p+4);
		fbrsize = (uvlong)beget4(p+8)<<32 | beget4(p+12);
		print("devtreeprop: framebuffer reserved %#llux+%#llux\n",
			fbrbase, fbrsize);
		return;
	}
	if(strncmp(path, "/cpus/cpu", 9) == 0 && strcmp(key, "reg") == 0){
		hartcnt++;		/* count harts the DTB lists (see confinit) */
		dtbcurhart = len >= 8? beget4(p+4): beget4(p);
		return;
	}
	if(strncmp(path, "/cpus/cpu@", 10) == 0 && strstr(path, "/interrupt-controller") != nil
	&& strcmp(key, "phandle") == 0 && len >= 4){
		if(ncpuintc < nelem(cpuintc)){
			cpuintc[ncpuintc].hart = dtbcurhart;
			cpuintc[ncpuintc].phandle = beget4(p);
			ncpuintc++;
		}
		return;
	}
	/*
	 * /cpus/timebase-frequency = CLINT mtime tick rate in Hz.  All kernel
	 * timer math (HZ scheduling, tsleep, IP-stack retransmit timers)
	 * depends on this being correct: 10MHz on qemu, 24MHz on the K1.
	 */
	if(strcmp(path, "/cpus") == 0
	   && strcmp(key, "timebase-frequency") == 0 && len >= 4)
		timebase = beget4(p);
	if(strncmp(path, "/chosen", 7) == 0){
		if(path[7] == 0){
			/* for dtbchosen: first property's header to last's end */
			if(chosen == nil)
				chosen = p - 12;	/* its DtProp */
			echosen = p + ((len + 3) & ~3);
		}
		if(strcmp(key, "bootargs") == 0){
			if(preloadedini)	/* don't clobber a plan9.ini */
				return;
			if(len > BOOTARGSLEN)
				len = BOOTARGSLEN;
			memmove(BOOTARGS, val, len);
			bootargs_set = 1;
			return;
		}
		if(strcmp(key, "stdout-path") == 0 || strcmp(key, "stdout_path") == 0){
			int n = len;
			if(n >= (int)sizeof(dtbstdout))
				n = sizeof(dtbstdout) - 1;
			memmove(dtbstdout, val, n);
			dtbstdout[n] = 0;
			return;
		}
	}
	if(strcmp(path, "/aliases") == 0 && strncmp(key, "serial", 6) == 0){
		int n = atoi(key + 6);
		int ln = len;
		if(n < 0 || n >= MAXDTBUARTS)
			return;
		if(ln >= (int)sizeof(dtbalias[0]))
			ln = sizeof(dtbalias[0]) - 1;
		memmove(dtbalias[n], val, ln);
		dtbalias[n][ln] = 0;
		return;
	}
	if(strcmp(path, "/aliases") == 0 && strncmp(key, "ethernet", 8) == 0){
		int n = atoi(key + 8);
		int ln = len;
		if(n < 0 || n >= MAXDTBETHERS)
			return;
		if(ln >= (int)sizeof(dtbethalias[0]))
			ln = sizeof(dtbethalias[0]) - 1;
		memmove(dtbethalias[n], val, ln);
		dtbethalias[n][ln] = 0;
		return;
	}
	if(isethernetnode(path)){
		Dtbether *e = findorallocether(path);
		int n;
		if(e == nil)
			return;
		if(strcmp(key, "reg") == 0 && len >= 16){
			e->base = ((uvlong)beget4(p) << 32) | beget4(p + 4);
			e->size = ((uvlong)beget4(p + 8) << 32) | beget4(p + 12);
		} else if(strcmp(key, "interrupts") == 0 && len >= 4){
			e->irq = beget4(p);
		} else if(strcmp(key, "interrupts-extended") == 0 && len >= 8){
			/* <phandle irq> — second cell is the source number */
			e->irq = beget4(p + 4);
		} else if(strcmp(key, "compatible") == 0){
			n = len;
			if(n >= (int)sizeof(e->compatible))
				n = sizeof(e->compatible) - 1;
			memmove(e->compatible, val, n);
			e->compatible[n] = 0;
		} else if(strcmp(key, "status") == 0){
			e->ok = (len >= 5 && strcmp((char*)val, "okay") == 0);
		} else if(strcmp(key, "local-mac-address") == 0 && len == 6
		   && memcmp(val, "\0\0\0\0\0\0", 6) != 0){
			memmove(e->mac, val, 6);
			e->hasmac = 1;
		} else if(strcmp(key, "mac-address") == 0 && len == 6 && !e->hasmac){
			memmove(e->mac, val, 6);
			e->hasmac = 1;
		} else if(strcmp(key, "k1x,apmu-base-reg") == 0 && len >= 4){
			/* SpacemiT extension: APMU MMIO base shared by all EMACs.
			 * K1 binding name. */
			e->apmubase = beget4(p);
		} else if(strcmp(key, "spacemit,apmu") == 0 && len >= 12){
			/*
			 * Older K3 binding: spacemit,apmu = <&syscon_apmu ctrl-off
			 * dline-off>; a phandle plus the two APMU offsets.
			 * Current K3 trees put those in the separate
			 * spacemit,ctrl-offset/dline-offset properties handled below.
			 * We don't resolve the phandle itself (there's only one
			 * APMU syscon on this SoC family; apmubase keeps its
			 * K3 default from etherpnp() unless k1x,apmu-base-reg
			 * says otherwise), just the two offset cells.
			 */
			e->ctrlregoff = beget4(p + 4);
			e->dlineregoff = beget4(p + 8);
		} else if(strcmp(key, "spacemit,ctrl-offset") == 0 && len >= 4){
			/* K3: per-EMAC APMU offset for clock/reset control. */
			e->ctrlregoff = beget4(p);
		} else if(strcmp(key, "spacemit,dline-offset") == 0 && len >= 4){
			/* K3: per-EMAC APMU offset for the RGMII delay line. */
			e->dlineregoff = beget4(p);
		} else if(strcmp(key, "ctrl-reg") == 0 && len >= 4){
			/* SpacemiT extension: per-EMAC offset into APMU for
			 * clock/reset control.  K1 binding name. */
			e->ctrlregoff = beget4(p);
		} else if(strcmp(key, "dline-reg") == 0 && len >= 4){
			/* SpacemiT extension: per-EMAC offset into APMU for
			 * the RGMII delay-line register.  K1 binding name. */
			e->dlineregoff = beget4(p);
		} else if(strcmp(key, "tx-phase") == 0 && len >= 4){
			/* SpacemiT extension: RGMII delay in degrees of the
			 * 125MHz clock; per-port board tuning.  K1 binding name. */
			e->txphase = beget4(p);
		} else if(strcmp(key, "rx-phase") == 0 && len >= 4){
			e->rxphase = beget4(p);
		} else if(strcmp(key, "spacemit,tx-phase") == 0 && len >= 4){
			/* Same thing, K3 binding name. */
			e->txphase = beget4(p);
		} else if(strcmp(key, "spacemit,rx-phase") == 0 && len >= 4){
			e->rxphase = beget4(p);
		} else if(strcmp(key, "emac,reset-gpio") == 0 && len >= 12){
			/* <phandle pin flags> — the PHY's reset line */
			e->rstpin = beget4(p + 4);
			e->rstactive = beget4(p + 8) & 1;
		} else if(strcmp(key, "snps,reset-gpios") == 0 && len >= 16){
			/*
			 * <&gpio bank offset flags> — K3's gpio controller has
			 * #gpio-cells = 3, so the pin is bank*32 + offset.
			 */
			e->rstpin = beget4(p + 4)*32 + beget4(p + 8);
			e->rstactive = beget4(p + 12) & 1;
		}
		return;
	}
	if(isufsnode(path)){
		Dtbufs *u = findorallocufs(path);
		int n;
		if(u == nil)
			return;
		if(strcmp(key, "reg") == 0 && len >= 16){
			/*
			 * #address-cells=2 #size-cells=2.  In the K3 device
			 * tree "reg = <0x0 0xc0e00000 0x0 0x40000>" is a
			 * single <addr size> pair (16 bytes) covering both
			 * UFSHC and UFS_MNG (UFS_MNG sits at +0x1B00, well
			 * inside the 0x40000 window) -- so mngbase stays 0
			 * here and the caller derives it via base+UfsMngOff.
			 * The len>=32 (two-pair) branch below is defensive
			 * only; no known K3 board actually emits it.
			 */
			u->base = ((uvlong)beget4(p) << 32) | beget4(p + 4);
			u->size = ((uvlong)beget4(p + 8) << 32) | beget4(p + 12);
			if(len >= 32){
				u->mngbase = ((uvlong)beget4(p + 16) << 32) | beget4(p + 20);
				u->mngsize = ((uvlong)beget4(p + 24) << 32) | beget4(p + 28);
			}
		} else if(strcmp(key, "interrupts") == 0 && len >= 4){
			/* interrupts = <135 0x4>; -- the first cell is the
			 * aplic_int number, matching K3 UM ch.7.1 exactly. */
			u->irq = beget4(p);
		} else if(strcmp(key, "interrupts-extended") == 0 && len >= 8){
			/* <phandle irq> — second cell is the source number,
			 * same convention as the ethernet block above */
			u->irq = beget4(p + 4);
		} else if(strcmp(key, "compatible") == 0){
			n = len;
			if(n >= (int)sizeof(u->compatible))
				n = sizeof(u->compatible) - 1;
			memmove(u->compatible, val, n);
			u->compatible[n] = 0;
		} else if(strcmp(key, "status") == 0){
			u->ok = (len >= 5 && strcmp((char*)val, "okay") == 0);
		}
		return;
	}
	if(strcmp(key, "compatible") == 0){
		/*
		 * Spot the SoC's external interrupt controller.  A "riscv,plic*"
		 * or "sifive,plic-1.0.0" compatible means plic.c can drive it; the PLIC's reg base is
		 * captured separately (see isintcnode branch below).  APLIC /
		 * IMSIC / MSI-only parts (e.g. K3) need a different driver and
		 * we leave dtbhasplic_ false for them.
		 */
		char *c;
		int rem = len;
		int n;
		for(c = (char*)val; rem > 0; ){
			int sl = strlen(c) + 1;
			if(strncmp(c, "riscv,plic", 10) == 0
			|| strcmp(c, "sifive,plic-1.0.0") == 0){
				dtbhasplic_ = 1;
				n = strlen(path);
				if(n >= (int)sizeof(dtbplicpath))
					n = sizeof(dtbplicpath) - 1;
				memmove(dtbplicpath, path, n);
				dtbplicpath[n] = 0;
			}
			c += sl;
			rem -= sl;
		}
	}
	if(isintcnode(path)){
		Dtbintc *ic = findorallocintc(path);
		if(ic != nil)
		if(strcmp(key, "reg") == 0 && len >= 8){
			/*
			 * /soc on K1 is #address-cells=2 #size-cells=2, so reg is
			 * 16 bytes; older qemu-virt uses 8.
			 */
			if(len >= 16){
				ic->base = ((uvlong)beget4(p) << 32) | beget4(p + 4);
				ic->size = ((uvlong)beget4(p + 8) << 32) | beget4(p + 12);
			} else {
				ic->base = beget4(p);
				ic->size = len >= 8? beget4(p + 4): 0;
			}
		} else if(strcmp(key, "compatible") == 0){
			ic->compatlen = len;
			if(ic->compatlen > (int)sizeof(ic->compatible) - 1)
				ic->compatlen = sizeof(ic->compatible) - 1;
			memmove(ic->compatible, val, ic->compatlen);
			ic->compatible[ic->compatlen] = 0;
		} else if((strcmp(key, "phandle") == 0 || strcmp(key, "linux,phandle") == 0) && len >= 4){
			ic->phandle = beget4(p);
		} else if(strcmp(key, "msi-parent") == 0 && len >= 4){
			ic->msiparent = beget4(p);
		} else if(strcmp(key, "riscv,ndev") == 0 && len >= 4){
			ic->nsrc = beget4(p);
		} else if(strcmp(key, "riscv,num-sources") == 0 && len >= 4){
			ic->nsrc = beget4(p);
		} else if(strcmp(key, "riscv,num-ids") == 0 && len >= 4){
			ic->nsrc = beget4(p);
		} else if(strcmp(key, "riscv,children") == 0){
			ic->haschildren = 1;
		} else if(strcmp(key, "interrupts-extended") == 0 && len >= 8){
			/* <cpu-intc-phandle cause> pairs, one per context */
			ic->extcause = beget4(p + 4);
			for(ic->next = 0; ic->next < nelem(ic->ext) && ic->next*4 < len; ic->next++)
				ic->ext[ic->next] = beget4(p + 4*ic->next);
		} else if(strcmp(key, "status") == 0){
			ic->ok = (len >= 5 && strcmp((char*)val, "okay") == 0);
		}
	}
	if(isuartnode(path)){
		Dtbuart *u = findorallocuart(path);
		int n;
		if(u == nil)
			return;
		if(strcmp(key, "reg") == 0 && len >= 8){
			/*
			 * Assume #address-cells=2, #size-cells=2 (true for /soc on K1).
			 * base = upper 64 bits; the next 64 bits are size, which we don't need.
			 */
			if(len >= 16)
				u->base = ((uvlong)beget4(p) << 32) | beget4(p + 4);
			else
				u->base = beget4(p);
		} else if(strcmp(key, "interrupts") == 0 && len >= 4){
			u->irq = beget4(p);
		} else if(strcmp(key, "reg-shift") == 0 && len == 4){
			u->regshift = beget4(p);
		} else if(strcmp(key, "compatible") == 0){
			n = len;
			if(n >= (int)sizeof(u->compatible))
				n = sizeof(u->compatible) - 1;
			memmove(u->compatible, val, n);
			u->compatible[n] = 0;
		} else if(strcmp(key, "status") == 0){
			u->ok = (len >= 5 && strcmp((char*)val, "okay") == 0);
		}
		return;
	}
}

/* skip the NOPs that overwrite a removed node or property */
static uchar*
dtbnop(uchar *p, uchar *e)
{
	while(p+4 <= e && beget4(p) == DtNop)
		p += 4;
	return p;
}

/*
 * The value of /chosen's property key and its length in *lenp, or
 * nil: for bindings a driver reads itself.  devtreenode checked the
 * properties before devtreeprop noted them.  The value is the live
 * blob's, which stays mapped for #P/dtb, so a driver can wipe a
 * secret it has taken, such as rng-seed.
 */
uchar*
dtbchosen(char *key, int *lenp)
{
	uchar *b, *p, *e;
	char *stab;
	int n;

	if(dtbblob(&b) < 0)
		return nil;
	stab = (char*)b + beget4(b+12);	/* off_dt_strings */
	e = echosen;
	for(p = dtbnop(chosen, e); p < e && beget4(p) == DtProp; p = dtbnop(p, e)){
		n = beget4(p+4);
		if(strcmp(stab + beget4(p+8), key) == 0){
			if(lenp != nil)
				*lenp = n;
			return p+12;
		}
		p += 12 + ((n + 3) & ~3);
	}
	return nil;
}

static uchar*
devtreenode(Devtree *t, uchar *p, char *cp, u32int iparent)
{
	uchar *e = (uchar*)t->stab;
	char *s;
	int n;

	if(p+4 > e || beget4(p) != DtBeginNode)
		return nil;
	p += 4;
	if((s = memchr((char*)p, 0, e - p)) == nil)
		return nil;
	n = s - (char*)p;
	cp += n;
	if(cp >= &t->path[sizeof(t->path)])
		return nil;
	memmove(cp - n, (char*)p, n);
	*cp = 0;
	p += (n + 4) & ~3;
	memset(&dtbcur, 0, sizeof dtbcur);
	memset(&dtbcurirq, 0, sizeof dtbcurirq);
	dtbcur.ok = 1;
	for(p = dtbnop(p, e); p+12 <= e && beget4(p) == DtProp; p = dtbnop(p, e)){
		n = beget4(p+4);
		if(p + 12 + n > e)
			return nil;
		s = t->stab + beget4(p+8);
		if(s < t->stab || s >= (char*)t->end
		|| memchr(s, 0, (char*)t->end - s) == nil)
			return nil;
		devtreeprop(t->path, s, p+12, n);
		p += 12 + ((n + 3) & ~3);
	}
	dtbmemnode(t->path);
	if(dtbcurirq.parent != 0)
		iparent = dtbcurirq.parent;
	if(dtbcurirq.ncell > 0 && ndtbirqs < nelem(dtbirqs)){
		dtbcurirq.parent = iparent;
		dtbirqs[ndtbirqs++] = dtbcurirq;
	}
	if(dtbcur.compatlen > 0){
		if(ndtbnodes < nelem(dtbnodes))
			dtbnodes[ndtbnodes++] = dtbcur;
		else
			print("dtb: node table full\n");
	}
	for(; p+4 <= e && beget4(p) == DtBeginNode; p = dtbnop(p, e)){
		*cp = '/';
		p = devtreenode(t, p, cp+1, iparent);
		if(p == nil)
			return nil;
	}
	if(p+4 > e || beget4(p) != DtEndNode)
		return nil;
	return p+4;
}

/*
 * Pick the interrupt controller(s) the kernel will drive.  A PLIC wins
 * when the DTB has one (K1, default qemu-virt).  Otherwise look for the
 * S-level half of an AIA pair: the IMSIC whose interrupts-extended
 * raises cause 9 (supervisor external), then the APLIC domain whose
 * msi-parent phandle points at it.  A direct-delivery APLIC (no IMSIC)
 * announces itself by raising cause 9; failing both, an APLIC without
 * riscv,children is at least not the M-level domain.  M-level nodes the
 * firmware marked disabled are skipped throughout.
 */
/* the PLIC context raising supervisor external interrupts on hart, or -1 */
static int
plicsctx(Dtbintc *ic, u32int hart)
{
	int i, j;

	for(i = 0; i < ncpuintc; i++){
		if(cpuintc[i].hart != hart)
			continue;
		for(j = 0; j+1 < ic->next; j += 2)
			if(ic->ext[j] == cpuintc[i].phandle && ic->ext[j+1] == 9)
				return j/2;
	}
	return -1;
}

/* the APLIC's #interrupt-cells is 2: <source IRQ_TYPE flags> */
static void
aplicsense(u32int phandle)
{
	Dtbirq *d;
	int i;

	for(d = dtbirqs; d < dtbirqs+ndtbirqs; d++){
		if(d->parent != phandle)
			continue;
		for(i = 0; i+1 < d->ncell; i += 2)
			if(d->cell[i] < nelem(irqsense))
				irqsense[d->cell[i]] = d->cell[i+1];
	}
}

/* IRQ_TYPE flags the DT gives APLIC source irq, or 0 */
int
dtbirqsense(int irq)
{
	if(irq < 0 || irq >= nelem(irqsense))
		return 0;
	return irqsense[irq];
}

static void
finishdtbintc(void)
{
	Dtbintc *ic, *im, *ap;
	int i;

	if(dtbhasplic_ && dtbplicpath[0] != 0){
		for(i = 0; i < ndtbintc; i++){
			ic = &dtbintc[i];
			if(strcmp(ic->path, dtbplicpath) == 0){
				soc.plic = (uchar*)(uintptr)ic->base;
				soc.plicsize = ic->size;
				soc.nplicsrc = ic->nsrc;
				soc.plicsctx = plicsctx(ic, m->hartid);
				return;
			}
		}
	}

	im = nil;
	for(i = 0; i < ndtbintc; i++){
		ic = &dtbintc[i];
		if(ic->ok && intccompat(ic, "riscv,imsic") && ic->extcause == 9){
			im = ic;
			break;
		}
	}
	ap = nil;
	for(i = 0; i < ndtbintc; i++){
		ic = &dtbintc[i];
		if(!ic->ok || !intccompat(ic, "riscv,aplic"))
			continue;
		if(im != nil && ic->msiparent == im->phandle){
			ap = ic;
			break;
		}
		if(ic->extcause == 9){
			ap = ic;
			break;
		}
		if(ap == nil && !ic->haschildren)
			ap = ic;
	}
	if(ap != nil){
		soc.aplic = (uchar*)(uintptr)ap->base;
		soc.aplicsize = ap->size;
		soc.naplicsrc = ap->nsrc;
		aplicsense(ap->phandle);
	}
	if(im != nil){
		soc.imsic = (uchar*)(uintptr)im->base;
		soc.imsicsize = im->size;
	}
}

/*
 * After the whole tree is walked, link each Dtbuart back to its serial<N>
 * alias and mark the entry that /chosen/stdout-path picks as the console.
 * soc.plic/soc.aplic/soc.imsic end up set (by finishdtbintc) if and only
 * if the DTB says where they are; otherwise intrinit() runs without
 * external interrupts.
 */
static void
finishdtbuarts(void)
{
	int i, j, k, n;
	char name[32], *path, *colon;

	for(i = 0; i < MAXDTBUARTS; i++){
		if(dtbalias[i][0] == 0)
			continue;
		for(j = 0; j < ndtbuarts; j++){
			if(strcmp(dtbuarts[j].path, dtbalias[i]) == 0){
				dtbuarts[j].aliasidx = i;
				break;
			}
		}
	}
	for(i = 0; i < MAXDTBETHERS; i++){
		if(dtbethalias[i][0] == 0)
			continue;
		for(j = 0; j < ndtbethers; j++){
			if(strcmp(dtbethers[j].path, dtbethalias[i]) == 0){
				dtbethers[j].aliasidx = i;
				break;
			}
		}
	}
	/*
	 * aliases are optional: hand enabled ether nodes that got no
	 * ethernetN alias the free indices, in node order, so a DTB that
	 * only aliases the first port still yields the others.
	 */
	for(j = 0; j < ndtbethers; j++){
		if(dtbethers[j].aliasidx >= 0 || !dtbethers[j].ok)
			continue;
		for(i = 0; i < MAXDTBETHERS; i++){
			for(k = 0; k < ndtbethers; k++)
				if(dtbethers[k].aliasidx == i)
					break;
			if(k == ndtbethers){
				dtbethers[j].aliasidx = i;
				break;
			}
		}
	}

	if(dtbstdout[0] == 0)
		return;
	n = strlen(dtbstdout);
	if(n >= (int)sizeof(name))
		n = sizeof(name) - 1;
	memmove(name, dtbstdout, n);
	name[n] = 0;
	if((colon = strchr(name, ':')) != nil)
		*colon = 0;
	if(strncmp(name, "serial", 6) == 0){
		int a = atoi(name + 6);
		if(a < 0 || a >= MAXDTBUARTS || dtbalias[a][0] == 0)
			return;
		path = dtbalias[a];
	} else {
		path = name;
	}
	for(j = 0; j < ndtbuarts; j++)
		if(strcmp(dtbuarts[j].path, path) == 0){
			dtbuarts[j].isconsole = 1;
			return;
		}
}

static int
parsedevtree(uchar *base)
{
	Devtree t[1];
	u32int total;

	if(base == nil || beget4(base) != DtHeader)
		return -1;
	total = beget4(base+4);
	if(total < 28)
		return -1;
	t->base = base;
	t->end = t->base + total;
	t->stab = (char*)base + beget4(base+12);
	if(t->stab >= (char*)t->end)
		return -1;
	/* the live blob, which #P/dtb reads after boot */
	memmapadd((uvlong)base, total, MemReserved);
	dtbmemrsv(base + beget4(base+16), t->end);
	devtreenode(t, base + beget4(base+8), t->path, 0);
	finishdtbintc();
	finishdtbuarts();
	if(preloadedini)
		plan9iniinit(BOOTARGS, 0);
	else if(bootargs_set)
		plan9iniinit(BOOTARGS, 1);
	return 0;
}

/*
 * a bootloader (or writeconf across a reboot) may have left a plan9.ini
 * at CONFADDR, the same convention u-boot boot scripts use on the arm boards:
 * zero the region, then load the file over it.  Accept it only
 * if it's NUL-terminated printable text containing a '='; anything else
 * is leftover memory, and configuration comes from the DTB instead.
 */
static int
inipreloaded(void)
{
	char *s;
	int n, eq;

	s = BOOTARGS;
	eq = 0;
	for(n = 0; n < BOOTARGSLEN; n++, s++){
		if(*s == 0)
			return n > 0 && eq;
		if(*s == '=')
			eq = 1;
		else if(*s == '\r')
			*s = '\n';	/* tolerate DOS line ends */
		else if((*s < ' ' && *s != '\n' && *s != '\t') || (uchar)*s >= 0x80)
			return 0;
	}
	return 0;
}

static char consoleidx[12];

/*
 * Firmware bootargs name the console the way the firmware's own
 * kernel does (console=ttyS0,115200), but bootrc and the uart driver
 * expect a Plan 9 serial index: bootrc turns $console into /dev/eiaN
 * for kbdfs.  When the value isn't an index, substitute the serial
 * alias of the uart the device tree picked as console.
 */
static void
fixconsoleconf(void)
{
	int i, j;
	char *v;

	if((i = findconf("console")) < 0)
		return;
	v = confval[i];
	if(*v >= '0' && *v <= '9')
		return;
	for(j = 0; j < ndtbuarts; j++){
		if(!dtbuarts[j].isconsole)
			continue;
		/*
		 * A console UART with no serialN alias is still the serial
		 * console; name it eia0 so the conventional console=0 works
		 * and bootrc's /dev/eia$console exists.
		 */
		if(dtbuarts[j].aliasidx < 0)
			dtbuarts[j].aliasidx = 0;
		snprint(consoleidx, sizeof consoleidx, "%d",
			dtbuarts[j].aliasidx);
		print("bootargsinit: console %q is not a serial index, using eia%s\n",
			v, consoleidx);
		confval[i] = consoleidx;
		break;
	}
}

void
bootargsinit(void)
{
	static char fenced[BOOTARGSLEN];

	bootconf = (char*)CONFADDR;
	if(peekb(bootconf) < 0)
		bootconf = fenced;
	preloadedini = inipreloaded();
	if(dtbphys == 0 || dtbphys == (uintptr)-1){
		print("bootargsinit: no DTB pointer from firmware\n");
		if(preloadedini)
			plan9iniinit(BOOTARGS, 0);
		return;
	}
	if(parsedevtree((uchar*)dtbphys) < 0){
		print("bootargsinit: no usable DTB at %#p\n", (void*)dtbphys);
		if(preloadedini)
			plan9iniinit(BOOTARGS, 0);
		return;
	}
	{
		int i, ndis;

		ndis = 0;
		for(i = 0; i < ndtbethers; i++)
			if(!dtbethers[i].ok)
				ndis++;
		print("bootargsinit: %d entries from %s, %d uart %d ether %d ufs nodes (%d ether disabled)\n",
			nconf, preloadedini? "plan9.ini": "DTB /chosen/bootargs",
			ndtbuarts, ndtbethers, ndtbufs, ndis);
	}
	fixconsoleconf();
}

char*
getconf(char *name)
{
	int i;

	if((i = findconf(name)) < 0)
		return nil;
	return confval[i];
}

void
setconfenv(void)
{
	int i;

	if(nconf < 0){
		/* use defaults when there was no configuration */
		ksetenv("console", "0", 1);
		return;
	}

	for(i = 0; i < nconf; i++){
		if(confname[i][0] != '*')
			ksetenv(confname[i], confval[i], 0);
		ksetenv(confname[i], confval[i], 1);
	}
}

void
writeconf(void)
{
	char *p, *q;
	int n;

	p = getconfenv();
	if(waserror()) {
		free(p);
		nexterror();
	}

	/* convert to name=value\n format */
	for(q=p; *q; q++) {
		q += strlen(q);
		*q = '=';
		q += strlen(q);
		*q = '\n';
	}
	n = q - p + 1;
	if(n >= BOOTARGSLEN)
		error("kernel configuration too large");
	memmove(BOOTARGS, p, n);
	memset(BOOTARGS+n, 0, BOOTARGSLEN-n);
	poperror();
	free(p);
}
