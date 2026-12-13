# AGENTS.md — 9front on riscv64 rva23-compliant boards

## Build environment

Builds run inside a 9front amd64 VM (`~/p9/run9.sh`: qemu, tmux session `p9`,
serial console logged to `~/p9/console.log`). Commands are sent to it with:

    ~/p9/p9cmd [-t seconds] 'rc command'

`p9cmd` types the command into the console and polls `console.log` for a
`MARK<pid><rand> $status` line. Default timeout 600 s.

### p9cmd rules

- **The command is parsed by rc, not sh.** Use rc syntax only:
  - Quotes are single quotes: `'error|mk:'`. `"` is not special in rc.
  - No backslash escapes. Plan 9 `grep` alternation is plain `|`, not `\|`.
  - Redirect stderr with `>[2=1]`; the exit status is `$status`, not `$?`.
  - `^` is rc's concatenation operator and `=` is the assignment token, so an
    unquoted regex like `grep ^== file` is a **syntax error** that kills the
    whole line (and the `MARK`). Quote every regex: `grep '^==' file`.
  - From bash, pass the rc command via a quoted heredoc so the single quotes
    survive: `cmd=$(cat <<'EOF' ... EOF); p9cmd "$cmd"`. Do not try `''` tricks.
- **Never let a command block on stdin.** `grep`, `cat`, `sed`, etc. with no
  file argument read the console; the `MARK` line never prints and `p9cmd`
  sits there until the timeout. Always give a filename.
- Keep timeouts modest. Redirect long build output to a file in the VM
  (`>/tmp/x.log >[2=1]`) and inspect it with a second, short `p9cmd`.
- **Check progress non-disruptively** instead of waiting blindly:
  - `tail -n 30 ~/p9/console.log` or `tail -f ~/p9/console.log`
  - `tmux capture-pane -pt p9 | tail`
  - `tmux attach -t p9 -r` (read-only)
- If a `p9cmd` is stuck on stdin, `tmux send-keys -t p9 C-d` sends EOF and
  lets it finish. To interrupt a running command send DEL (0x7f):
  `tmux send-keys -t p9 BSpace`. **Never use `DC`** — it sends the escape
  sequence `ESC [ 3 ~`, which lands in rc's input line and corrupts the next
  command (`bad character in file name: './echo'`).
- If a `p9cmd` is waiting on a `MARK` that will never come (e.g. the line was
  a syntax error), release it by typing the mark yourself:
  `tmux send-keys -t p9 -l 'echo MARK<id> reason'; tmux send-keys -t p9 Enter`.
  The id is in `pgrep -af p9cmd` / the console log.
- Long builds: run them in the background inside the VM
  (`rc /tmp/build.rc >/tmp/build.log >[2=1] &`) and poll with short `p9cmd`s
  (`tail -3 /tmp/build.log`), rather than one huge timeout.
- Cross-compile for the target with `objtype=riscv64 mk ...` in `/sys/src`.

## Coding standard

All C written for 9front **must follow the Plan 9 C style** (`style(6)`,
`/sys/doc/comp.ms`, and the surrounding kernel sources):

- Tabs for indentation, never spaces; `/* */` comments only, no `//`.
- Keep the code readable, understandable and simple on its own; 
  add terse explanatory comments only where needed to help with understanding.
- Do not explain history or attribution of code in comments; rather explain
  the reasoning behind each change, and any other explanation that seems necessary,
  in the git commit message.  
- When comments are needed, keep them in the pre-2026 style: prefer short
  comments which do not need to be complete sentences; otherwise, each
  sentence in a multi-sentence comment must start with a capital letter and use
  proper punctuation.
- Function layout: return type on its own line, name at column 0, opening
  brace on its own line. `if`/`for`/`while` braces on the same line.
- All declarations at the top of the block; no mixed declarations and code,
  no `for(int i...)`.
- Plan 9 types and libs: `u8int`/`u32int`/`uintptr`/`uvlong`, `nil` not
  `NULL`, `nelem()`, `print`/`fprint`/`snprint`, `malloc`/`mallocz`,
  `USED()`, `SET()`. Includes: `<u.h>`, `<libc.h>` (kernel: `u.h`,
  `../port/lib.h`, `mem.h`, `dat.h`, `fns.h`, `io.h`).
- No `const` decoration, no `static inline`, no C99/C11-isms the Plan 9
  compilers (`?c`) don't accept. No `#ifdef` configuration — use `mkfile`s
  and the port/arch split instead.
- Short lowercase identifiers, no camelCase. Kernel errors via
  `error()`/`waserror()`/`poperror()`; user space via `werrstr()`/`sysfatal()`.
- Match the conventions of the file being edited.

## Commit messages

- Try to keep the first line (summary) less than 72 characters
- Word-wrap the rest of the commit message at column 72; try to adjust
  text to avoid breaking lines too early, within reason
- If a patch adjusts something that was wrong earlier, and it's clear
  which patch got it wrong, add Amends <hash>. Reference the hash
  (separately or in prose) when something is being extended or continued.
- Explain reasoning thoroughly but succinctly, including details that
  might have been omitted from code comments
- Add an Assisted-By: footer (not co-authored-by)
