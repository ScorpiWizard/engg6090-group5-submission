# leak-check

Scans files before they are published and flags anything private.
Python 3.9+, standard library only. Uses `exiftool`, `pdftotext` and `pdfinfo` when installed
(it warns and skips that part when a tool is missing).

## What it checks
- Network: tailnet addresses and names, private LAN and unique-local IPv6 addresses, local
  (mDNS) host names, MAC addresses, device serials, `--hostname` values. Documentation
  ranges, range notation (`10.0.0.0/8`, "A.B.0.0 to A.B.255.255") and dotted version numbers
  after a word like "version" are allowed.
- Accounts: email addresses (also spelled out with "at"/"dot"), campus logins, student
  numbers, phone numbers, locations near campus, Wi-Fi settings and defaults, keys and tokens
  (GitHub, AWS, Google, OpenAI, Tailscale, SSH, PEM and PGP private keys), quoted secrets in
  password/token assignments. A fake marker counts only inside the value itself, never in a
  comment later on the line.
- Working material: internal note files and wording, agent and tooling wording, workstation
  names, absolute home paths (the robot's own accounts are allowed).
- Private words from a word list (see below).
- Junk files: backups, editor leftovers, caches, OS metadata files.
- Inside files: UTF-16 text, gzip, tar and zip content (any member, nested archives, by
  content not by extension), image metadata (GPS, camera, owner), PDF text and metadata,
  Office authors and comment authors, STEP headers, GLB JSON, strings in other binaries,
  symlink targets (the link text, never what it points to). Large text is scanned whole.

The output names the file, line and category only. It never prints the matched text.
A file name that matches a private word is shown as `<name hidden>`.

## Usage
    python3 tools/leak-check/leak_check.py [--words FILE]... [--quiet] PATH...
    python3 tools/leak-check/leak_check.py --staged REPO          # what the next commit adds
    python3 tools/leak-check/leak_check.py --pre-push REMOTE REPO # reads pre-push lines on stdin

Exit 0 = clean, 1 = hits found, 2 = usage error (or no word list with `--require-words`).
Inside a git work tree a PATH scan covers what git would commit (tracked plus untracked,
minus ignored files). `--staged` and `--pre-push` scan git objects, not the work tree.

## Word list
One entry per line, `#` comments, case-insensitive, matched between letters and digits
(so `_` and `-` do not hide a word); a leading `=` makes the entry case-sensitive.
Looked up in this order: `--words FILE` (may be repeated), the `LEAK_CHECK_WORDS`
environment variable, `private-words.txt` beside the script (git-ignored, never committed).
A plain run without a list warns; the git hooks refuse to run without one.

## allow.txt
Accept one reviewed value with `<glob><TAB><category><TAB>sha256:<16 hex>`; get the hash with
`--show-hash`. Write the reason on a comment line above. `secret-value` hits can never be
accepted. When a commit or push changes `allow.txt`, the checker or the hooks, the hooks print
a warning banner so the change gets reviewed.

## Git hooks
`.githooks/pre-commit` scans the staged content and file names. `.githooks/pre-push` scans
every file version, file name and commit message in the commits being pushed (a leak that a
later commit removed still blocks the push). Enable them once per clone:

    git config core.hooksPath .githooks

Another repository can use the same hooks with the absolute path of this folder:

    git -C /path/to/other-repo config core.hooksPath /absolute/path/to/this-repo/.githooks

## Tests
    cd tools/leak-check && python3 -m unittest -v
