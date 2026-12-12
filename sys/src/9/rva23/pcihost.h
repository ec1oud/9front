/*
 * Config-space backends.  A single rva20 or rva23 kernel can run on
 * boards with different PCI host bridges; exactly one backend
 * registers before the PCI core scans, and pcicfgrw*() dispatches to
 * it.  The QEMU ECAM host and the K1 DWC root complex provide the
 * two implementations.
 */
typedef struct Pcihost Pcihost;
struct Pcihost {
	char	*name;
	int	(*cfgrw8)(int tbdf, int rno, int data, int read);
	int	(*cfgrw16)(int tbdf, int rno, int data, int read);
	int	(*cfgrw32)(int tbdf, int rno, int data, int read);
};

void	pcihostregister(Pcihost*);
