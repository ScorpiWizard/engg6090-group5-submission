#!/usr/bin/env python3
"""Leak check: find things that must not be published in this repository.

Scans text files, file names and the metadata of images, videos, PDFs, Office
files, 3MF/zip containers, STEP headers and GLB files for private addresses,
e-mail addresses, keys and tokens, home-folder paths, Wi-Fi details, machine
names, internal working notes and words from a private word list.

It never prints the text it found: only the path, the line and a category.

Usage: python3 leak_check.py [--words FILE]... [--quiet] PATH...
       python3 leak_check.py --staged [--require-words] REPO        (pre-commit hook)
       python3 leak_check.py --pre-push REMOTE [--require-words] REPO  (pre-push hook,
                                                    reads the ref lines on stdin)
Exit code: 0 clean, 1 at least one hit, 2 usage error (or no word list with
--require-words).
Python 3.9+, standard library only. Uses exiftool, pdftotext and pdfinfo when
they are installed (a warning is printed when one is missing).
"""
import argparse
import bisect
import fnmatch
import gzip
import hashlib
import io
import json
import os
import re
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
import zipfile
from collections import namedtuple

Hit = namedtuple("Hit", "path line category detail", defaults=(None,))

HERE = os.path.dirname(os.path.abspath(__file__))
WORDS_NAME = "private-words.txt"
ALLOW_FILE = os.path.join(HERE, "allow.txt")

MAX_TEXT_BYTES = 16 * 1024 * 1024     # text is read and scanned in chunks of this size (whole file)
MAX_BINARY_BYTES = 16 * 1024 * 1024   # printable-string scan chunk of other binaries
MAX_UNPACK_BYTES = 64 * 1024 * 1024   # at most this much of a gzip stream, zip or tar member
MAX_DEPTH = 4                         # nested archives
STEP_HEADER_BYTES = 256 * 1024        # STEP: only the header (up to DATA;)
MODEL_MEMBER_BYTES = 256 * 1024       # 3MF .model members: only the start
ZIP_MEMBER_BYTES = 16 * 1024 * 1024

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".tif", ".tiff", ".heic", ".webp", ".gif"}
VIDEO_EXT = {".mov", ".mp4", ".m4v"}
ZIP_EXT = {".zip", ".docx", ".xlsx", ".pptx", ".3mf", ".odt", ".ods", ".odp"}
STEP_EXT = {".step", ".stp"}

# ---------------------------------------------------------------- patterns
# Some literals below are written with a one-letter class like [a] so that
# this file does not match its own patterns.

OCT = r"(?:25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)"
PRE = r"(?<![\d.])"
POST = r"(?!\.?\d)"
CIDR = re.compile(r"/\d{1,2}\b")


def _is_range(m, text):
    """An address ending in .0 and followed by /NN is a range, not a host."""
    return m.group(0).endswith(".0") and CIDR.match(text, m.end()) is not None


IPV4 = r"\d{1,3}\.\d{1,3}\.\d{1,3}\.\d{1,3}"
RANGE_WORD = r"\s*(?:to|through|thru|-|\u2013|\u2014|\.\.)\s*"
VERSION_WORD = re.compile(r"(?:\bv|\bversion|\bver\.?|\brelease|\bfirmware|\bfw|\btool|\bbuild"
                          r"|\brev\.?|\bsdk|\bdriver|\blibrary|\bpackage)\s*[:=]?\s*$", re.IGNORECASE)


def _range_sentence(m, text):
    """'A.B.C.0 to A.B.255.255' written out as a range: both ends pass."""
    a = m.group(0)
    after = re.match(RANGE_WORD + "(" + IPV4 + r")(?!\.?\d)", text[m.end():m.end() + 40])
    if after and a.endswith(".0") and after.group(1).endswith(".255"):
        return True
    before = re.search("(" + IPV4 + ")" + RANGE_WORD + "$", text[max(0, m.start() - 40):m.start()])
    return bool(before and before.group(1).endswith(".0") and a.endswith(".255"))


def _version_ok(m, text):
    """A dotted version number after a word like 'version' or 'tool', not an address."""
    line_start = text.rfind("\n", 0, m.start()) + 1
    return VERSION_WORD.search(text[max(line_start, m.start() - 30):m.start()]) is not None


def _ip_ok(m, text):
    return _is_range(m, text) or _range_sentence(m, text) or _version_ok(m, text)


def _tailscale_ok(m, text):
    if m.group(0) == ".".join(["100"] * 4):   # fixed service address
        return True
    return _ip_ok(m, text)


FILE_TLDS = {"png", "jpg", "jpeg", "gif", "svg", "webp", "js", "ts", "css",
             "py", "md", "json", "html", "pdf"}


def _email_ok(m, text):
    addr = m.group(0).lower()
    local, _, domain = addr.partition("@")
    if addr == "git" + "@github.com":
        return True
    if "noreply" in local or "no-reply" in local or "noreply" in domain:
        return True
    for d in ("example.com", "example.org", "example.net"):
        if domain == d or domain.endswith("." + d):
            return True
    if domain.rsplit(".", 1)[-1] in ("invalid", "test", "example", "localhost"):
        return True   # reserved names (RFC 2606), never a real mailbox
    if domain.rsplit(".", 1)[-1] in FILE_TLDS and re.fullmatch(r"\d(?:\.\d)?x\.\w+", domain):
        return True   # image density names only: icon@2x.png, logo@1.5x.svg
    if "fake" in local or (domain == "openssh.com" and local.startswith("sk-")):
        return True   # fixtures marked fake; ssh key type names like sk-ssh-ed25519@openssh.com
    if local in ("robot", "pi") and domain.endswith(".local"):
        return True   # the robot's own login on its own host name
    return False


FAKE_MARK = re.compile(r"fake|example|placeholder|dummy|changeme|replace|test|sample|demo|your[-_]|x{4,}|\.\.\.|<", re.IGNORECASE)


PUBLIC_NETWORKS = {"edu" + "roam", "uog-wifi-" + "secure", "campus-wifi"}   # institution-wide network names, not private


def _wifi_ok(m, text):
    """Pass placeholders, shell/code expressions, empty values, public campus networks and fixtures marked fake."""
    v = m.group(1)
    if v.lower() in PUBLIC_NETWORKS:
        return True
    if v == "" or v[0] in "<$%{[*(\\/" or FAKE_MARK.search(v):
        return True
    if v.lower() in {"none", "null", "true", "false", "str", "string", "bytes", "optional"}:
        return True
    if re.match(r"[A-Za-z_][\w]*[.(]", v):        # code: args.psk, cfg.get(...)
        return True
    return False                                  # a marker elsewhere on the line does not count


def _key_ok(m, text):
    """Pass keys and tokens whose body or comment marks them as fake or a template."""
    if m.group(0).startswith("-----"):
        return False                              # a private key block is never fine
    end = text.find("\n", m.end())
    rest = text[m.start():end if end >= 0 else len(text)].split()
    if rest and rest[0].startswith(("ssh-", "ecdsa-")):
        token = rest[1] if len(rest) > 1 else ""  # the key body; the comment does not count
    else:
        token = re.split(r"[\s\"'`,;)\]}]", text[m.start():m.start() + 300], maxsplit=1)[0]
    return bool(FAKE_MARK.search(token))         # only the value itself can mark it fake


def _secret_value_ok(m, text):
    """psk=/password= values and tskey auth/client tokens pass only as <placeholders>, code or FAKE fixtures."""
    v = m.group("v") if m.groupdict().get("v") is not None else m.group(0)
    if v == "" or v[0] in "<$%{[*(/\\" or re.search("fake", v, re.IGNORECASE):
        return True
    if v.lower() in {"none", "null", "true", "false", "str", "string", "bytes", "optional"}:
        return True
    if re.match(r"[A-Za-z_]\w*[.(]", v):
        return True
    return False                                  # a marker elsewhere on the line does not count


ENGINEERING_WAVES = {"square", "sine", "cosine", "sinus", "triangle", "triangular", "sawtooth", "saw",
                     "pulse", "carrier", "standing", "sound", "shock", "full", "half", "pwm", "step",
                     "radio", "micro", "light", "pressure", "travelling", "traveling", "short", "long",
                     "p", "s", "a", "the", "one", "each", "per"}


def _wave_ok(m, text):
    """'square wave 5 V' is engineering; 'fix' or '(' before 'wave <N>' marks a work-round note."""
    prev = re.search(r"([A-Za-z]+)[\s-]*$", text[max(0, m.start() - 20):m.start()])
    if prev and prev.group(1).lower() in {"fix", "audit", "review", "privacy", "work", "in", "of", "from", "by"}:
        return False
    if prev and prev.group(1).lower() in ENGINEERING_WAVES:
        return True
    return False


def _mac_ok(m, text):
    v = re.sub(r"[:-]", "", m.group(0)).lower()
    return v in {"000000000000", "ffffffffffff", "001122334455", "aabbccddeeff", "0123456789ab",
                 "123456789abc"}


def _student_ok(m, text):
    """A 7-digit number is a student number only in a student-number context or a file-name slot."""
    before = text[max(0, m.start() - 40):m.start()]
    after = text[m.end():m.end() + 1]
    if re.search(r"(?i)(?:student|\bid\b|\bnumber\b|\bno\.?|#)[^\n\d]{0,20}$", before):
        return False
    if before[-1:] in ("_", "-") and (after in ("_", "-", ".") or after == ""):
        return False
    return True


def _phone_ok(m, text):
    """Digits inside a space- or comma-separated number table are data, not a phone number."""
    return (re.search(r"\d[ ,]$", text[max(0, m.start() - 2):m.start()]) is not None
            or re.match(r"[ ,]\d", text[m.end():m.end() + 2]) is not None)


def _login_ok(m, text):
    s0 = text.rfind("\n", 0, m.start()) + 1
    e0 = text.find("\n", m.end())
    line = text[s0:e0 if e0 >= 0 else len(text)]
    return re.search(r"(?i)uoguelph|gryph|central\s+log\s*in|log\s*in\s+as", line) is None


def _mdns_ok(m, text):
    name = m.group(0)[:-len(".local")].lower()
    return name in {"g5-robot", "your-robot", "robot", "raspberrypi"} or FAKE_MARK.search(name) is not None


def _hostname_ok(m, text):
    v = m.group(1)
    return v == "" or v[0] in "<$%{[*(\"'" or v.lower().startswith("g5-robot") or FAKE_MARK.search(v) is not None


def _lead_ok(m, text):
    word = m.group(0).lower()[5:]
    return word.split("-")[0] in {"free", "acid", "in", "out", "time", "screw",
                                  "lag", "angle", "based", "tin", "ms"}


I = re.IGNORECASE

PATTERNS = [
    ("tailscale-ip", re.compile(PRE + r"100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7])\."
                                + OCT + r"\." + OCT + POST), _tailscale_ok),
    ("tailscale-ipv6-node", re.compile(r"f[d]7a:115c:a1e0::?[0-9a-f]", I), None),
    ("private-ip", re.compile(
        PRE + r"(?:10\." + OCT + r"\." + OCT + r"\." + OCT
        + r"|192\.168\." + OCT + r"\." + OCT
        + r"|172\.(?:1[6-9]|2\d|3[01])\." + OCT + r"\." + OCT + ")" + POST),
     _ip_ok),
    # unique-local IPv6 (fc00::/7) hosts; the range itself (fd00::/8) passes
    ("private-ip", re.compile(r"(?<![0-9A-Fa-f:])f[cd][0-9a-f]{2}:[0-9a-f:]*:[0-9a-f]+(?![0-9a-f:]*/\d)", I), None),
    ("email", re.compile(r"(?<![\w.%+-])[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+"
                         r"(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}\b"), _email_ok),
    # spelled-out addresses: "at" and "dot" written as words, in brackets or plain
    ("email", re.compile(r"\b[A-Za-z0-9._%+-]+\s*(?:\[at\]|\(at\)|\{at\}|<at>)\s*[A-Za-z0-9-]+"
                         r"(?:\s*(?:\[dot\]|\(dot\)|\{dot\}|<dot>|\.)\s*[A-Za-z0-9-]+)+", I), None),
    ("email", re.compile(r"\b[A-Za-z0-9._%+-]+\s+at\s+(?:uogu[e]lph|gm[a]il|outl[o]ok|hotm[a]il|yah[o]o|icl[o]ud"
                         r"|prot[o]n(?:mail)?|l[i]ve|m[a]il)\s+dot\s+[a-z]{2,}\b", I), None),
    ("campus-login", re.compile(r"\buogu[e]lph\\+[A-Za-z0-9._-]+", I), None),
    ("campus-login", re.compile(r"\b[a-z]{2,8}\d{2,3}\b"), _login_ok),
    ("student-number", re.compile(r"(?<![A-Za-z0-9.#,])[01]\d{6}(?![A-Za-z0-9]|[.,]\d)"), _student_ok),
    ("phone", re.compile(r"(?<![\w.+-])(?:\+?1[ .-]?)?(?:\([2-9]\d{2}\)\s?|[2-9]\d{2}[ .-])\d{3}[ .-]\d{4}"
                         r"(?![\w-]|\.\d)"), _phone_ok),
    # location near campus (southern Ontario): a "lat" key, or a lat,lon pair that is not part of a number list
    ("gps", re.compile(r"\blat(?:itude)?[\"']?\s*[:=]\s*4[2-5]\.\d{3,}", I), None),
    ("gps", re.compile(r"(?<![\d.,])4[2-5]\.\d{2,}\s*,\s*-(?:7[5-9]|8[0-3])\.\d{2,}(?![\d.]|\s*,\s*-?\d)"), None),
    ("mac-address", re.compile(r"(?<![0-9A-Fa-f:-])[0-9A-Fa-f]{2}([:-])[0-9A-Fa-f]{2}(?:\1[0-9A-Fa-f]{2}){4}"
                               r"(?![0-9A-Fa-f:-])"), _mac_ok),
    ("mac-address", re.compile(r"(?:\bmac\b|chip[_ ]?id|efuse)[^\n]{0,40}?\b(?:0x)?[0-9A-F]{12}\b", I), None),
    ("device-serial", re.compile(r"^[ \t]*Serial[ \t]*:[ \t]*[0-9a-f]{16}[ \t]*$", re.M | I), None),
    ("mdns-name", re.compile(r"(?<![\w.@${-])[A-Za-z0-9][A-Za-z0-9-]*\.local\b(?![.\w(])"), _mdns_ok),
    ("machine-name", re.compile(r"--hostn[a]me[= ]+([^\s,;)]*)"), _hostname_ok),
    # the all-zero tailnet "tail0000" is a documentation placeholder, not a real tailnet
    ("tailnet-name", re.compile(r"\b[a-z0-9](?:[a-z0-9-]*[a-z0-9])?\.ts\.net\b", I),
     lambda m, line: m.group(0).lower() == "tail0000.ts.net"),
    # Wi-Fi: only an assignment with a real-looking value fires (a network name after "=" ), never the
    # bare words or file names (wifi.txt, .nmconnection) that tools and docs must use.
    ("wifi", re.compile(r"(?<![A-Za-z0-9-])(?:ss[i]d|p[s]k|ident[i]ty|anonymous-identity|wpa_pass[p]hrase"
                        r"|wifi_?pass(?:word)?)[\"']?\s*(?:=|:\s*)[\"']?([^\s\"'#;,]*)", I), _wifi_ok),
    # defaults: add_argument("--ssid", default="..."), ${SSID:-...}
    ("wifi", re.compile(r"[\"']--?(?:wifi[-_]?)?(?:ss[i]d|p[s]k|network)[\"'][^)\n]*?\bdefault\s*=\s*[\"']([^\"'\n]*)[\"']", I),
     _wifi_ok),
    ("wifi", re.compile(r"\$\{\w*(?:SS[I]D|P[S]K):?[-=]([^}\n]*)\}", I), _wifi_ok),
    ("key-or-token", re.compile(
        r"-{5}BEGIN[A-Z ]* PRIVATE KEY(?: BLOCK)?-{5}"
        r"|\bssh-(?:ed25519|rsa|dss)\s+AAAA"
        r"|\becdsa-sha2-\S+\s+AAAA"
        r"|\bgh[pousr]_[A-Za-z0-9]{20,}"
        r"|\bgithub_pat_[A-Za-z0-9_]{20,}"
        r"|\btskey-[A-Za-z0-9-]{6,}"
        r"|\bxox[abp]-[A-Za-z0-9-]{6,}"
        r"|\b(?:AKIA|ASIA)[0-9A-Z]{16}\b"
        r"|\bAIza[0-9A-Za-z_-]{30,}"
        r"|\bsk-(?:proj-|svcacct-)?[A-Za-z0-9_-]{20,}"
        r"|\bsk-ant-[A-Za-z0-9_-]{6,}"), _key_ok),
    ("key-or-token", re.compile(r"aws_secret_access_key[\"']?\s*[=:]\s*[\"']?[A-Za-z0-9/+]{40}", I), None),
    # secret-value: can NOT be silenced by allow.txt (checked in add()).
    ("secret-value", re.compile(r"(?<![\w-])(?:p[s]k|pass[w]ord|pass[w]d)[\"']?\s*(?:=|:\s*)[\"']?(?P<v>[^\s\"'#;,]*)", I),
     _secret_value_ok),
    ("secret-value", re.compile(r"\btskey-(?:a[u]th|cl[i]ent)-[A-Za-z0-9-]{4,}"), _secret_value_ok),
    ("secret-assignment", re.compile(
        r"(?<![A-Za-z0-9])(?:password|passwd|secret|api_?key|token)['\"]?\s*[=:]\s*"
        r"(['\"])[^\s'\"<$\{][^\s'\"]{5,}\1", I), None),
    ("internal-note", re.compile(
        r"\bC[L]AUDE\.md\b|\bAGE[N]TS\.md\b|\bN[O]W\.md\b|\bNEXT-SES[S]ION"
        r"|\bCONT[E]XT\.md\b|\bPRO[B]E\.md\b|HAND[O]FF|\bCOO[R]D-"
        r"|\bBR[I]EF\.md\b|_BR[I]EF|\bCONTR[A]CT-W\d|\bMAR[K]-FILL|\bFILL-IN-GU[I]DE"), None),
    ("internal-note", re.compile(r"_stat[u]s/|_resea[r]ch/|_submission-w[o]rk|\bscr[a]tchpad"
                                 r"|\bl[e]ad\s+br[i]efs?\b|\bhand-?[o]ff\s+(?:notes?|files?|docs?)\b"
                                 r"|\bag[e]nts?\s+owns?\b|\baud[i]tor(?:'s|s)?\b", I), None),
    ("internal-note", re.compile(r"\bw[a]ve\s*\d", I), _wave_ok),
    ("agent-wording", re.compile(r"\b(?:the|an?|this|that|each|every|one|another|other)\s+ag[e]nts?\s+"
                                 r"(?:wrote|owns?|did|added|made|changed|fixed|edited|left|reported|ran|found"
                                 r"|checked)\b", I), None),
    ("agent-wording", re.compile(
        r"\bsub-?a[g]ents?\b|\bmain\s+ses[s]ion\b|\borchestr[a]tor\b"
        r"|\bc[l]aude\b(?!\s+Shannon)|\bteam\s+le[a]d\b", I), None),
    ("agent-wording", re.compile(r"\blead-[a-z][a-z0-9]*", I), _lead_ok),
    ("agent-wording", re.compile(r"(?<![\w-])w[1-9]-[a-z]{2,}[a-z0-9-]*"), None),   # lead names w<N>-<name>; a washer called w2-m3 passes
    ("agent-wording", re.compile(r"\b[Ll]ead [A-F]\b(?![\w-])|\b[Ll]ead(?:'s)? (?:assumption|instruction)|\bfor the lead\b"), None),
    ("machine-name", re.compile(r"\bnew[p]c\b|\bferr[a]ri\b|\bleg[i]on\b(?!\s+of\b)"
                                r"|\bwin[b]ox\b|\bbox\.[s]h\b", I), None),
    ("machine-name", re.compile(r"\bDESK[T]OP-[A-Z0-9]{3,}|\\jo[b]s\\"), None),
    ("home-path", re.compile(r"/Users/(?!Shared\b)[A-Za-z0-9._-]+"
                             r"|/home/(?!(?:robot|pi|user|username|ubuntu)\b)[A-Za-z0-9._-]+"
                             r"|\b[A-Za-z]:(?:\\{1,4}|/)[Uu][Ss][Ee][Rr][Ss](?:\\{1,4}|/)"
                             r"|(?<![\w/~.])~[a-z][a-z0-9_-]*/"), None),
]

JUNK_DIRS = {".impeccable", ".pytest_cache", "__pycache__"}
JUNK_FILES = {".DS_Store", "Thumbs.db"}


def junk_name(name):
    return (name in JUNK_FILES or name.endswith((".bak", ".pyc", ".orig", "~"))
            or ".bak-" in name)


# ---------------------------------------------------------------- word list
def load_words(path):
    """Return a list of compiled regexes for the private-word list (one path or a list of paths)."""
    ci, cs = [], []
    lines = []
    for p in ([path] if isinstance(path, str) else path):
        with open(p, encoding="utf-8", errors="replace") as f:
            lines.extend(f.readlines())
    if True:
        for raw in lines:
            w = raw.strip()
            if not w or w.startswith("#"):
                continue
            if w.startswith("="):
                if w[1:].strip():
                    cs.append(re.escape(w[1:].strip()))
            else:
                ci.append(re.escape(w))
    out = []
    for words, flags in ((ci, I), (cs, 0)):
        if words:
            words.sort(key=len, reverse=True)
            out.append(re.compile(r"(?<![A-Za-z0-9])(?:" + "|".join(words) + r")(?![A-Za-z0-9])", flags))
    return out


def find_words_file(words_arg):
    if words_arg:
        return words_arg
    env = os.environ.get("LEAK_CHECK_WORDS")
    if env:
        return env
    p = os.path.join(HERE, WORDS_NAME)
    return p if os.path.isfile(p) else None


# ---------------------------------------------------------------- allow list
def value_hash(value):
    """Short fingerprint of a matched value, for allow.txt. The value itself is never printed."""
    return "sha256:" + hashlib.sha256(value.encode("utf-8", "replace")).hexdigest()[:16]


def load_allow(path=ALLOW_FILE):
    """Entries: <glob><TAB><category><TAB>sha256:<16 hex>. The hash names the one accepted value;
    an entry without a hash (whole file) is ignored with a warning."""
    rules = []
    if not path or not os.path.isfile(path):
        return rules
    with open(path, encoding="utf-8") as f:
        for raw in f:
            line = raw.rstrip("\n")
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            parts = [p.strip() for p in (line.split("\t") if "\t" in line else line.split())]
            if len(parts) != 3 or not parts[2].startswith("sha256:"):
                print("warning: allow.txt entry ignored (needs <glob> TAB <category> TAB sha256:...): %s"
                      % parts[0], file=sys.stderr)
                continue
            rules.append(tuple(parts))
    return rules


# ---------------------------------------------------------------- scanner
def full_value(m, text):
    """The whole key or token (a pattern matches only its start), so an allow.txt hash names one key."""
    end = re.compile(r"[^\s\"'`,;)\]}]*").match(text, m.end()).end()
    if re.match(r"(?:ssh-|ecdsa-)", m.group(0)):
        nxt = re.compile(r"[^\s\"'`]*").match(text, end).end()
        end = nxt
    return text[m.start():end]


EMPTY_TREE = "4b825dc642cb6eb9a060e54bf8d69288fbee4904"
GUARD_FILES = ("tools/leak-check/allow.txt", "tools/leak-check/leak_check.py",
               ".githooks/pre-commit", ".githooks/pre-push")


def sniff(head, name):
    """Kind of content, by magic bytes first and extension second."""
    ext = os.path.splitext(name)[1].lower()
    if head[:2] == b"\x1f\x8b":
        return "gzip"
    if head[:4] in (b"PK\x03\x04", b"PK\x05\x06"):
        return "zip"
    if head[:5] == b"%PDF-":
        return "pdf"
    if (head[:3] == b"\xff\xd8\xff" or head[:4] in (b"\x89PNG", b"GIF8", b"II*\x00", b"MM\x00*")
            or head[:2] == b"BM" and ext in (".bmp", ".dib") or head[4:8] == b"ftyp"
            or head[:4] == b"RIFF" and head[8:12] in (b"WEBP", b"AVI ")):
        return "media"
    if ext in IMAGE_EXT or ext in VIDEO_EXT:
        return "media"
    if len(head) >= 262 and head[257:262] == b"ustar":
        return "tar"
    if ext == ".pdf":
        return "pdf"
    if ext in ZIP_EXT:
        return "zip"
    if ext in STEP_EXT:
        return "step"
    if ext == ".stl":
        return "stl"
    if ext == ".glb" or head[:4] == b"glTF":
        return "glb"
    return "plain"


def utf16_text(head):
    """Encoding name when the bytes look like UTF-16 text, else None."""
    if head[:2] in (b"\xff\xfe", b"\xfe\xff"):
        return "utf-16"
    sample = head[:4096]
    if len(sample) >= 16:
        even, odd = sample[0::2], sample[1::2]
        if odd.count(0) > 0.8 * len(odd) and even.count(0) < 0.1 * len(even):
            return "utf-16-le"
        if even.count(0) > 0.8 * len(even) and odd.count(0) < 0.1 * len(odd):
            return "utf-16-be"
    return None


class Scanner:
    def __init__(self, words_file=None, allow_file=ALLOW_FILE, warn=None, no_git=False):
        self.word_res = load_words(words_file) if words_file else []
        self.allow = load_allow(allow_file)
        self.hits = []
        self.warned = set()
        self.warn = warn or (lambda msg: print(msg, file=sys.stderr))
        self.media = []   # (abs, display, key) for exiftool, batched
        self.no_git = no_git
        self.show_hash = False
        self._tmp = None

    # -- helpers
    def _warn_once(self, msg):
        if msg not in self.warned:
            self.warned.add(msg)
            self.warn(msg)

    def tool(self, name):
        if shutil.which(name):
            return True
        self._warn_once("skipped: %s missing" % name)
        return False

    def tmpfile(self, data, name):
        """Write in-memory content (a git blob, an archive member) where exiftool/pdftotext can read it."""
        if self._tmp is None:
            self._tmp = tempfile.mkdtemp(prefix="leak-check-")
        p = os.path.join(self._tmp, "%d%s" % (len(os.listdir(self._tmp)),
                                              os.path.splitext(name)[1].lower()[:10]))
        with open(p, "wb") as f:
            f.write(data)
        return p

    def cleanup(self):
        if self._tmp:
            shutil.rmtree(self._tmp, ignore_errors=True)
            self._tmp = None

    def text_matches(self, text):
        """Yield (offset, category, matched text) for every hit in text."""
        for cat, rx, ok in PATTERNS:
            for m in rx.finditer(text):
                if ok is None or not ok(m, text):
                    yield m.start(), cat, full_value(m, text) if cat == "key-or-token" else m.group(0)
        for rx in self.word_res:
            for m in rx.finditer(text):
                yield m.start(), "private-word", m.group(0)

    def text_categories(self, text):
        """Yield (offset, category) for every hit in text."""
        for off, cat, _ in self.text_matches(text):
            yield off, cat

    def name_hit(self, name):
        for _, cat in self.text_categories(name):
            return cat
        return None

    def add(self, display, key, line, cat, detail=None, value=None):
        if cat != "secret-value" and value is not None:     # secret-value is never silenced
            vh = value_hash(value)
            for glob, acat, ahash in self.allow:
                if acat == cat and ahash == vh and fnmatch.fnmatch(key, glob):
                    return
        if self.show_hash and value is not None:
            detail = ("%s, " % detail if detail else "") + value_hash(value)
        h = Hit(display, line, cat, detail)
        if h not in self.hits:
            self.hits.append(h)

    def scan_text(self, text, display, key, detail=None, line_base=0):
        starts = None
        seen = set()
        for off, cat, val in self.text_matches(text):
            if starts is None:
                starts = [0] + [m.end() for m in re.finditer("\n", text)]
            line = bisect.bisect_right(starts, off) + line_base
            if (line, cat, val) not in seen:
                seen.add((line, cat, val))
                self.add(display, key, line, cat, detail, val)

    def scan_text_stream(self, f, display, key, encoding="utf-8", detail=None):
        """Scan a text stream of any length in chunks cut at line ends."""
        line_base = 0
        rest = ""
        reader = io.TextIOWrapper(f, encoding=encoding, errors="replace", newline="")
        while True:
            chunk = reader.read(MAX_TEXT_BYTES)
            if not chunk:
                break
            chunk = rest + chunk
            cut = chunk.rfind("\n") + 1
            if cut == 0 and len(chunk) < 4 * MAX_TEXT_BYTES:
                rest = chunk
                continue
            body, rest = (chunk[:cut], chunk[cut:]) if cut else (chunk, "")
            self.scan_text(body, display, key, detail, line_base)
            line_base += body.count("\n")
        if rest:
            self.scan_text(rest, display, key, detail, line_base)
        reader.detach()                                   # leave the caller's file open

    def scan_strings(self, f, display, key, detail="binary strings"):
        """Printable ASCII and UTF-16LE runs of a binary, in chunks."""
        seen = set()
        tail = b""
        while True:
            data = f.read(MAX_BINARY_BYTES)
            if not data:
                break
            data = tail + data
            tail = data[-256:]
            runs = [m.group(0).decode("ascii") for m in re.finditer(rb"[\x20-\x7e]{6,}", data)]
            runs += [m.group(0).decode("utf-16-le") for m in re.finditer(rb"(?:[\x20-\x7e]\x00){6,}", data)]
            for _, cat, val in self.text_matches("\n".join(runs)):
                if (cat, val) not in seen:
                    seen.add((cat, val))
                    self.add(display, key, None, cat, detail, val)

    def scan_fields(self, fields, display, key, label):
        """fields: dict name -> str. Text categories, file level."""
        for name, value in fields.items():
            for _, cat, val in self.text_matches(str(value)):
                self.add(display, key, None, cat, "%s %s" % (label, name), val)

    # -- paths
    def masked(self, rel):
        parts = rel.split("/")
        return "/".join("<name hidden>" if self.name_hit(p) else p for p in parts)

    def check_names(self, rel, display_base, key, reported):
        """File-name checks on the components of rel (relative to the scan arg)."""
        parts = rel.split("/")
        for i, comp in enumerate(parts):
            sub = "/".join(parts[:i + 1])
            is_dir = i < len(parts) - 1
            if sub in reported:
                if self.name_hit(comp):
                    return False     # already reported, stop at hidden folder
                continue
            cat = self.name_hit(comp)
            parent = self.masked("/".join(parts[:i]))
            if cat:
                reported.add(sub)
                shown = os.path.join(display_base, parent, "<name hidden>")
                self.add(os.path.normpath(shown), key, None, cat,
                         "folder name" if is_dir else "file name")
                return False
            if (is_dir and comp in JUNK_DIRS) or (not is_dir and junk_name(comp)):
                reported.add(sub)
                self.add(os.path.normpath(os.path.join(display_base, parent, comp)),
                         key, None, "junk-file", "folder" if is_dir else None)
        return True

    # -- file types
    def scan_file(self, abspath, display, key):
        try:
            if os.path.islink(abspath):           # the link text, not what it points to
                self.scan_text(os.readlink(abspath), display, key, "symlink target")
                return
            with open(abspath, "rb") as f:
                head = f.read(4096)
                kind = sniff(head, abspath)
                if kind == "media":
                    self.media.append((abspath, display, key))
                elif kind == "pdf":
                    self.scan_pdf(abspath, display, key)
                elif kind in ("plain",) :
                    f.seek(0)
                    self.scan_plain_stream(f, head, display, key)
                else:
                    f.seek(0)
                    self.scan_data(f.read(MAX_UNPACK_BYTES), display, key, abspath, 0, kind)
        except (OSError, zipfile.BadZipFile, tarfile.TarError, EOFError, ValueError) as e:
            self._warn_once("skipped: %s (%s)" % (display, type(e).__name__))

    def scan_plain_stream(self, f, head, display, key):
        enc = utf16_text(head)
        if enc:
            return self.scan_text_stream(f, display, key, enc)
        if b"\0" not in head[:8192]:
            f.seek(0)
            try:                                       # strict UTF-8 check on a sample
                head.decode("utf-8")
                ok = True
            except UnicodeDecodeError as e:
                ok = e.start > len(head) - 4
            if ok:
                return self.scan_text_stream(f, display, key)
        f.seek(0)
        self.scan_strings(f, display, key)

    def scan_data(self, data, display, key, name, depth=0, kind=None):
        """Scan in-memory content: a git blob, an archive member or an unpacked stream."""
        kind = kind or sniff(data[:4096], name)
        if depth > MAX_DEPTH:
            self._warn_once("skipped: %s (archives nested too deep)" % display)
            return
        if kind == "gzip":
            with gzip.GzipFile(fileobj=io.BytesIO(data)) as g:
                inner = g.read(MAX_UNPACK_BYTES)
            base = name[:-3] if name.lower().endswith(".gz") else name
            if base.lower().endswith(".tgz"):
                base = base[:-4] + ".tar"
            return self.scan_data(inner, display, key, base, depth + 1)
        if kind == "zip":
            return self.scan_zip(io.BytesIO(data), display, key, depth)
        if kind == "tar":
            return self.scan_tar(data, display, key, depth)
        if kind in ("media", "pdf"):
            p = self.tmpfile(data, name)
            if kind == "media":
                self.media.append((p, display, key))
            else:
                self.scan_pdf(p, display, key)
            return
        if kind == "step":
            head = data[:STEP_HEADER_BYTES]
            cut = head.find(b"DATA;")
            return self.scan_text((head[:cut] if cut >= 0 else head).decode("utf-8", "replace"), display, key)
        if kind == "stl":
            if data[:5].lower() == b"solid":
                return self.scan_text_stream(io.BytesIO(data), display, key)
            return self.scan_text(data[:80].decode("latin-1"), display, key, "stl header")
        if kind == "glb":
            return self.scan_glb(io.BytesIO(data), display, key)
        self.scan_plain_stream(io.BytesIO(data), data[:8192], display, key)

    def scan_glb(self, f, display, key):
        head = f.read(20)
        if len(head) < 20 or head[:4] != b"glTF":
            f.seek(0)
            return self.scan_strings(f, display, key)
        clen, ctype = struct.unpack("<II", head[12:20])
        if ctype != 0x4E4F534A:       # "JSON"
            return
        chunk = f.read(min(clen, MAX_UNPACK_BYTES))
        self.scan_text(chunk.decode("utf-8", "replace"), display, key, "glb json")

    def member_name_hit(self, name, mdisp, mkey):
        for _, cat, val in self.text_matches(name):
            self.add(mdisp, mkey, None, cat, "member name", val)
            return

    def scan_zip(self, f, display, key, depth=0):
        with zipfile.ZipFile(f) as z:
            for info in z.infolist():
                if info.is_dir():
                    continue
                name = info.filename
                mdisp = display + "!" + self.masked(name)
                mkey = key + "!" + name
                self.member_name_hit(name, mdisp, mkey)
                limit = MODEL_MEMBER_BYTES if name.lower().endswith(".model") else MAX_UNPACK_BYTES
                with z.open(info) as m:
                    data = m.read(limit)
                self.scan_data(data, mdisp, mkey, name, depth + 1)
                if name == "docProps/core.xml" or name == "docProps/app.xml":
                    text = data.decode("utf-8", "replace")
                    for tag in ("dc:creator", "cp:lastModifiedBy", "Company", "Manager"):
                        mm = re.search(r"<%s[^>]*>([^<]*)</%s>" % (tag, tag), text)
                        if mm and mm.group(1).strip():
                            self.add(mdisp, mkey, None, "office-author", tag.split(":")[-1])
                elif re.search(r"(?:comments|people|commentsExtended|commentsIds)\w*\.xml$", name):
                    text = data.decode("utf-8", "replace")
                    if re.search(r"""\b(?:w|w15):(?:author|initials)=["'][^"']+["']""", text):
                        self.add(mdisp, mkey, None, "office-author", "comment author")

    def scan_tar(self, data, display, key, depth=0):
        with tarfile.open(fileobj=io.BytesIO(data)) as t:
            for info in t:
                mdisp = display + "!" + self.masked(info.name)
                mkey = key + "!" + info.name
                self.member_name_hit(info.name, mdisp, mkey)
                if info.issym() or info.islnk():
                    self.scan_text(info.linkname, mdisp, mkey, "symlink target")
                elif info.isfile():
                    m = t.extractfile(info)
                    if m is not None:
                        self.scan_data(m.read(MAX_UNPACK_BYTES), mdisp, mkey, info.name, depth + 1)

    def scan_pdf(self, abspath, display, key):
        if self.tool("pdftotext"):
            r = subprocess.run(["pdftotext", "-layout", "-q", abspath, "-"],
                               capture_output=True, timeout=120)
            self.scan_text(r.stdout.decode("utf-8", "replace"), display, key, "page text")
        if self.tool("pdfinfo"):
            r = subprocess.run(["pdfinfo", abspath], capture_output=True, timeout=60)
            fields = {}
            for line in r.stdout.decode("utf-8", "replace").splitlines():
                k, sep, v = line.partition(":")
                if sep and k.strip() in ("Author", "Creator", "Producer", "Title",
                                         "Subject", "Keywords"):
                    fields[k.strip()] = v.strip()
            if fields.get("Author"):
                self.add(display, key, None, "pdf-metadata", "Author")
            for name, value in fields.items():
                for _, cat, val in self.text_matches(value):
                    self.add(display, key, None, "pdf-metadata", "%s: %s" % (name, cat), val)
                    break

    META_TAGS = {"Make", "Model", "Artist", "Creator", "OwnerName", "SerialNumber",
                 "CameraSerialNumber", "LensSerialNumber", "Author"}
    SKIP_GROUPS = {"File", "System", "ExifTool", "Composite", "SourceFile"}

    def flush_media(self):
        items, self.media = self.media, []
        if not items or not self.tool("exiftool"):
            return
        for i in range(0, len(items), 100):
            chunk = items[i:i + 100]
            r = subprocess.run(["exiftool", "-j", "-G0", "-q", "-q", "-charset",
                                "filename=utf8"] + [c[0] for c in chunk],
                               capture_output=True, timeout=300)
            try:
                records = json.loads(r.stdout.decode("utf-8", "replace") or "[]")
            except ValueError:
                records = []
            by_src = {rec.get("SourceFile"): rec for rec in records}
            for abspath, display, key in chunk:
                rec = by_src.get(abspath, {})
                flagged = []
                fields = {}
                for k, v in rec.items():
                    group, _, tag = k.rpartition(":")
                    if k == "SourceFile" or group in self.SKIP_GROUPS:
                        continue
                    sval = v if isinstance(v, str) else json.dumps(v)
                    if (tag.startswith("GPS") or tag in self.META_TAGS) and sval.strip():
                        if tag not in flagged:
                            flagged.append(tag)
                    if isinstance(v, str) and not v.startswith("(Binary data"):
                        fields[tag] = v
                if flagged:
                    self.add(display, key, None, "image-metadata", ", ".join(flagged))
                self.scan_fields(fields, display, key, "metadata")

    # -- file lists
    def list_files(self, arg):
        """Yield (abspath, rel_to_arg, allow_key)."""
        p = os.path.realpath(arg)
        d = p if os.path.isdir(p) else os.path.dirname(p)
        top = None if self.no_git else git_toplevel(d)
        if top:
            rel = os.path.relpath(p, top)
            cmd = ["git", "-C", top, "ls-files", "-co", "--exclude-standard", "-z"]
            if rel != ".":
                cmd += ["--", rel]
            r = subprocess.run(cmd, capture_output=True)
            if r.returncode == 0:
                for f in sorted(set(r.stdout.decode("utf-8", "replace").split("\0"))):
                    a = os.path.join(top, f)
                    if f and (os.path.isfile(a) or os.path.islink(a)):
                        yield a, os.path.relpath(a, p) if os.path.isdir(p) else "", f
                return
        if os.path.isfile(p):
            yield p, "", os.path.basename(p)
            return
        for root, dirs, files in os.walk(p):
            dirs[:] = sorted(x for x in dirs if x != ".git")
            for name in sorted(files):
                a = os.path.join(root, name)
                if os.path.isfile(a) or os.path.islink(a):
                    r = os.path.relpath(a, p)
                    yield a, r, r

    def scan_paths(self, paths):
        for arg in paths:
            reported = set()
            in_git = not self.no_git and git_toplevel(
                os.path.realpath(arg) if os.path.isdir(arg) else os.path.dirname(os.path.realpath(arg)))
            for a, rel, key in self.list_files(arg):
                if os.path.basename(a) == WORDS_NAME:
                    if in_git:      # listed by git: tracked or not ignored, so it would be published
                        self.add(os.path.normpath(os.path.join(arg, rel)) if rel else arg, key, None,
                                 "internal-note", "private word list would be published")
                    continue
                if rel:
                    if not self.check_names(rel.replace(os.sep, "/"), arg, key, reported):
                        display = os.path.normpath(os.path.join(arg, self.masked(rel)))
                    else:
                        display = os.path.normpath(os.path.join(arg, rel))
                else:
                    display = arg
                self.scan_file(a, display, key)
        self.flush_media()
        self.cleanup()
        return self.hits

    def scan_commit_text(self, text, display, key):
        """Author, committer and message of a commit. No line is exempt."""
        starts = [0] + [m.end() for m in re.finditer("\n", text)]
        seen = set()
        for off, cat, val in self.text_matches(text):
            line = bisect.bisect_right(starts, off)
            if (line, cat, val) not in seen:
                seen.add((line, cat, val))
                self.add(display, key, line, cat, "author, committer or message", val)

    # -- git objects (hooks)
    def scan_blobs(self, top, entries):
        """entries: list of (path, mode, blob sha). Scans the stored content, not the work tree."""
        reported = set()
        shas = [sha for _, mode, sha in entries if mode != "160000"]
        blobs = cat_blobs(top, shas)
        for path, mode, sha in entries:
            if mode == "160000":
                continue                                  # submodule: its own repository
            if os.path.basename(path) == WORDS_NAME:
                self.add(path, path, None, "internal-note", "private word list would be published")
                continue
            display = path if self.check_names(path, "", path, reported) else self.masked(path)
            data = blobs.get(sha, b"")
            try:
                if mode == "120000":
                    self.scan_text(data.decode("utf-8", "replace"), display, path, "symlink target")
                else:
                    self.scan_data(data, display, path, path)
            except (OSError, zipfile.BadZipFile, tarfile.TarError, EOFError, ValueError) as e:
                self._warn_once("skipped: %s (%s)" % (display, type(e).__name__))
        self.flush_media()
        self.cleanup()
        return self.hits


def git_out(top, *args, stdin=None):
    r = subprocess.run(["git", "-C", top] + list(args), capture_output=True, input=stdin)
    if r.returncode != 0:
        raise RuntimeError("git %s: %s" % (args[0], r.stderr.decode("utf-8", "replace").strip()))
    return r.stdout


def cat_blobs(top, shas):
    """Read many blobs with one git cat-file --batch."""
    shas = sorted(set(shas))
    out = {}
    if not shas:
        return out
    raw = git_out(top, "cat-file", "--batch", stdin=("\n".join(shas) + "\n").encode())
    pos = 0
    while pos < len(raw):
        nl = raw.index(b"\n", pos)
        head = raw[pos:nl].decode().split()
        pos = nl + 1
        if len(head) < 3 or head[1] == "missing":
            continue
        size = int(head[2])
        out[head[0]] = raw[pos:pos + size]
        pos += size + 1
    return out


def parse_raw_diff(raw):
    """'git diff-tree/diff-index -z' raw output -> [(path, new mode, new sha)] for added or changed files."""
    out = []
    parts = raw.split(b"\0")
    i = 0
    while i < len(parts):
        meta = parts[i].decode("utf-8", "replace")
        if not meta.startswith(":"):
            i += 1
            continue
        fields = meta[1:].split()
        status = fields[4][0] if len(fields) > 4 else "M"
        n_paths = 2 if status in "RC" else 1
        paths = [p.decode("utf-8", "replace") for p in parts[i + 1:i + 1 + n_paths]]
        i += 1 + n_paths
        if status == "D" or not paths:
            continue
        out.append((paths[-1], fields[1], fields[3]))
    return out


def staged_entries(top):
    """What the next commit adds or changes: index blobs that differ from HEAD."""
    try:
        git_out(top, "rev-parse", "--verify", "-q", "HEAD")
        base = "HEAD"
    except RuntimeError:
        base = EMPTY_TREE
    raw = git_out(top, "diff-index", "--cached", "-z", "--no-renames", "--diff-filter=ACMRTUXB", base)
    return parse_raw_diff(raw)


def push_commits(top, remote, ref_lines):
    """Commits a push would send, from the pre-push stdin lines."""
    zero = "0" * 40
    commits = []
    for line in ref_lines:
        parts = line.split()
        if len(parts) != 4:
            continue
        local_ref, local_sha, remote_ref, remote_sha = parts
        if set(local_sha) == {"0"}:
            continue                                  # deleting a remote branch
        known = set(remote_sha) != {"0"} and subprocess.run(
            ["git", "-C", top, "cat-file", "-e", remote_sha + "^{commit}"], capture_output=True).returncode == 0
        if known:
            revs = git_out(top, "rev-list", local_sha, "^" + remote_sha)
        else:                                         # new branch or unknown remote tip
            revs = git_out(top, "rev-list", local_sha, "--not", "--remotes=" + remote)
        for c in revs.decode().split():
            if c not in commits:
                commits.append(c)
    return commits


def commit_entries(top, commits):
    seen = set()
    out = []
    for c in commits:
        raw = git_out(top, "diff-tree", "-r", "-m", "--root", "--no-renames", "--no-commit-id", "-z", c)
        for e in parse_raw_diff(raw):
            if (e[0], e[2]) not in seen:
                seen.add((e[0], e[2]))
                out.append(e)
    return out


def guard_notice(entries, label):
    """Say loudly when the check's own files change in what is being checked."""
    changed = sorted({p for p, _, _ in entries if p in GUARD_FILES or p.endswith("/" + GUARD_FILES[0])})
    for p in changed:
        print("!" * 72, file=sys.stderr)
        print("!! %s changes %s" % (label, p), file=sys.stderr)
        print("!! This file decides what the leak check accepts. Review the change before publishing:", file=sys.stderr)
        print("!!     git diff --cached -- %s   (or git log -p -- %s)" % (p, p), file=sys.stderr)
        print("!" * 72, file=sys.stderr)


def git_toplevel(d):
    if not shutil.which("git"):
        return None
    try:
        r = subprocess.run(["git", "-C", d, "rev-parse", "--show-toplevel"],
                           capture_output=True, timeout=30)
    except (OSError, subprocess.SubprocessError):
        return None
    if r.returncode != 0:
        return None
    return r.stdout.decode("utf-8", "replace").strip() or None


def scan(paths, words_file=None, allow_file=ALLOW_FILE, warn=None):
    """Python API: return a list of Hit(path, line, category, detail)."""
    if isinstance(paths, str):
        paths = [paths]
    wf = find_words_file(words_file)
    return Scanner(wf, allow_file, warn).scan_paths(paths)


def format_hit(h):
    tail = " (%s)" % h.detail if h.detail else ""
    if h.line:
        return "%s:%d: %s%s" % (h.path, h.line, h.category, tail)
    return "%s: %s%s" % (h.path, h.category, tail)


NO_WORDS_HELP = ("leak check: no private word list found, so names and IDs would not be checked.\n"
                 "Supply it in one of these ways, then retry:\n"
                 "  export LEAK_CHECK_WORDS=/absolute/path/to/private-words.txt\n"
                 "  ln -s /absolute/path/to/private-words.txt %s\n"
                 "(the list is never committed; private-words.txt is git-ignored)" % os.path.join(HERE, WORDS_NAME))


def main(argv=None):
    ap = argparse.ArgumentParser(description="Find private data before it is published.")
    ap.add_argument("--words", action="append",
                    help="private word list, may be repeated (default: LEAK_CHECK_WORDS, "
                         "then private-words.txt beside this script)")
    ap.add_argument("--quiet", action="store_true",
                    help="print nothing when clean")
    ap.add_argument("--require-words", action="store_true",
                    help="fail (exit 2) when no word list is found; the git hooks use this")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--staged", action="store_true",
                      help="scan what the next commit adds or changes (index blobs and their names) "
                           "in the repository at PATH, not the work tree")
    mode.add_argument("--pre-push", metavar="REMOTE",
                      help="scan every file and commit message a push would send; reads the "
                           "pre-push ref lines on stdin")
    ap.add_argument("--show-hash", action="store_true",
                    help="add the sha256 fingerprint of each hit (for allow.txt entries; never the value)")
    ap.add_argument("paths", nargs="+")
    args = ap.parse_args(argv)
    for p in args.paths:
        if not os.path.exists(p):
            ap.error("no such path: %s" % p)
    for w in args.words or []:
        if not os.path.isfile(w):
            ap.error("word list not found: %s" % w)
    wf = args.words or find_words_file(None)
    if isinstance(wf, str) and not os.path.isfile(wf):
        wf = None
    if not wf:
        if args.require_words:
            print(NO_WORDS_HELP, file=sys.stderr)
            return 2
        print("warning: no private word list found; scanning without it", file=sys.stderr)
    scanner = Scanner(wf)
    scanner.show_hash = args.show_hash
    if args.staged or args.pre_push:
        if len(args.paths) != 1:
            ap.error("--staged and --pre-push take one repository path")
        top = git_toplevel(os.path.realpath(args.paths[0]))
        if not top:
            ap.error("not a git work tree: %s" % args.paths[0])
        try:
            if args.staged:
                entries = staged_entries(top)
                guard_notice(entries, "this commit")
                hits = scanner.scan_blobs(top, entries)
            else:
                commits = push_commits(top, args.pre_push, sys.stdin.read().splitlines())
                entries = commit_entries(top, commits)
                guard_notice(entries, "this push")
                hits = scanner.scan_blobs(top, entries)
                for c in commits:
                    meta = git_out(top, "log", "-1", "--format=%an <%ae>%n%cn <%ce>%n%B", c)
                    scanner.scan_commit_text(meta.decode("utf-8", "replace"), "commit " + c[:10], c)
                hits = scanner.hits
        except RuntimeError as e:
            print("leak check: %s" % e, file=sys.stderr)
            return 2
    else:
        hits = scanner.scan_paths(args.paths)
    for h in hits:
        print(format_hit(h))
    files = {h.path.split("!")[0] for h in hits}
    if hits or not args.quiet:
        print("leak check: %d hit(s) in %d file(s)" % (len(hits), len(files)))
    return 1 if hits else 0


if __name__ == "__main__":
    sys.exit(main())
