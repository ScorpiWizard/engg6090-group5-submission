"""Tests for leak_check.py. Sensitive samples are built from pieces at runtime."""
import contextlib
import gzip
import io
import importlib.util
import os
import shutil
import subprocess
import tarfile
import tempfile
import unittest
import unittest.mock
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("leak_check", os.path.join(HERE, "leak_check.py"))
lc = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(lc)

J = "".join
CASES = {
    "tailscale-ip": J(["host = 100.", "101.2.3"]),
    "private-ip": J(["addr 192.", "168.4.20"]),
    "email": J(["mail ", "alice", "@", "uni", ".ca"]),
    "tailnet-name": J(["pi.tail", "1234.", "ts.net"]),
    "wifi": J(["ss", "id=", "HomeNet"]),
    "key-or-token": J(["gh", "p_", "a" * 36]),
    "secret-assignment": J(["pass", "word = ", '"', "hunter22x", '"']),
    "internal-note": J(["see CLAU", "DE.md"]),
    "agent-wording": J(["the sub", "agent did it"]),
    "machine-name": J(["ssh new", "pc"]),
    "home-path": J(["/Us", "ers/", "alice/code"]),
}
# real-looking values must keep failing (the guard is not weakened)
REAL = {
    "wifi": [J(["ps", "k=", "Tr0ub4dor&3horse"]), J(["SS", "ID=", "Smith Family 5G"]),
             J(["ident", "ity=", "jdoe42"])],
    "key-or-token": [J(["tskey-", "auth-", "k3Jx9QmP2vT7"]),
                     J(["ssh-", "ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIGq8", "Zr4pLm2Nw7Xc5Vb9Kd1Hs3Jf6Tq0Ye8Ua user@laptop"]),
                     J(["-----BEGIN OPENSSH ", "PRIVATE KEY-----"])],
    "email": [J(["jane.doe", "@", "gmail", ".com"])],
}
# placeholders and fixtures marked fake pass
FAKES = [
    J(["SS", "ID=<network name>"]), J(["PS", "K=<password>"]), J(["ps", "k=FAKEPSK123"]),
    J(["ps", "k=\"\"", ""]), J(["ss", 'id="${line#*=}"']), "use wifi.txt or a .nmconnection profile",
    J(["tskey-", "auth-FAKEFAKEFAKE"]), J(["ssh-", "ed25519 AAAAC3NzaC1lZDI1NTE5AAAAIFAKEFAKEFAKEFAKE ta@fake"]),
    J(["ssh-", "ed25519 AAAA...replace-with-your-key"]), J(["fake", "@", "example.invalid"]),
    J(["sk-ssh-ed25519", "@", "openssh.com"]), J(["pass", "word: str"]),
]
ALLOWED = [
    J(["100.64.", "0.0/10"]), J(["100.100.", "100.100"]), J(["10.", "0.0.0/8"]),
    J(["192.0.", "2.7"]), J(["no", "reply@", "github.com"]), J(["bob@", "example.com"]),
    J(["*.", "ts.net"]), "token = next_token()", J(["/ho", "me/", "robot/x"]),
    "version 1.10.2.3.4", "a brief note",
]


class Base(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.words = os.path.join(self.d, "w.lst")
        with open(self.words, "w") as f:
            f.write("# test words\nzorblax\n")
        self.root = os.path.join(self.d, "r")
        os.mkdir(self.root)

    def tearDown(self):
        shutil.rmtree(self.d, ignore_errors=True)

    def put(self, name, text):
        p = os.path.join(self.root, name)
        with open(p, "w", encoding="utf-8") as f:
            f.write(text)
        return p

    def cats(self, path=None):
        hits = lc.scan([path or self.root], words_file=self.words,
                       allow_file=os.path.join(self.d, "none.txt"), warn=lambda m: None)
        return {h.category for h in hits}


class TestCategories(Base):
    def test_each_category(self):
        for cat, line in CASES.items():
            with self.subTest(cat=cat):
                p = self.put("f.txt", "ok line\n" + line + "\n")
                self.assertIn(cat, self.cats(p))

    def test_allowed_cases(self):
        for line in ALLOWED:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                self.assertEqual(set(), self.cats(p))

    def test_real_values_fail(self):
        for cat, lines in REAL.items():
            for line in lines:
                with self.subTest(line=line):
                    p = self.put("f.txt", line + "\n")
                    self.assertIn(cat, self.cats(p))

    def test_fake_and_placeholder_pass(self):
        for line in FAKES:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                self.assertEqual(set(), self.cats(p))

    def test_wifi_file_names_pass(self):
        self.put("wifi.txt.example", "# template\n")
        self.put(J(["wifi-hotspot.nmconn", "ection.example"]), "# template\n")
        self.assertEqual(set(), self.cats())

    def test_secret_value_not_allowable(self):
        real = [J(["ps", "k=", "Tr0ub4dor3horse"]), J(["PS", "K=", "Hunter2Secret99"]),
                J(["pass", "word: ", "S3kr1tPass"]), J(["tskey-", "client-", "k3Jx9QmP2vT7"])]
        allow = os.path.join(self.d, "allow.txt")
        with open(allow, "w") as f:
            f.write("*\t*\n")      # allow everything: secret-value must still fire
        for line in real:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                hits = lc.scan([p], words_file=self.words, allow_file=allow, warn=lambda m: None)
                self.assertIn("secret-value", {h.category for h in hits})
        for line in [J(["PS", "K=<password>"]), J(["ps", "k=FAKEPSK123"]), J(["tskey-", "auth-FAKEFAKE"]),
                     J(["pass", "word=$PASS"]), "password: str"]:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                hits = lc.scan([p], words_file=self.words, allow_file=allow, warn=lambda m: None)
                self.assertNotIn("secret-value", {h.category for h in hits})

    def test_clean_file(self):
        p = self.put("clean.py", "def f(x):\n    return x + 1\n")
        self.assertEqual(set(), self.cats(p))

    def test_private_word(self):
        p = self.put("n.txt", "built by Zorblax\n")
        self.assertIn("private-word", self.cats(p))

    def test_junk_file(self):
        self.put("a.bak", "x\n")
        self.assertIn("junk-file", self.cats())

    def test_docx_creator(self):
        p = os.path.join(self.root, "d.docx")
        with zipfile.ZipFile(p, "w") as z:
            z.writestr("docProps/core.xml",
                       '<cp:coreProperties xmlns:cp="c" xmlns:dc="d"><dc:creator>Someone</dc:creator>'
                       "</cp:coreProperties>")
            z.writestr("word/document.xml", "<w:t>hello</w:t>")
        self.assertIn("office-author", self.cats(p))

    @unittest.skipUnless(shutil.which("exiftool"), "exiftool missing")
    def test_image_metadata(self):
        p = os.path.join(self.root, "i.jpg")
        # smallest valid JPEG
        jpg = bytes.fromhex(
            "ffd8ffe000104a46494600010100000100010000ffdb004300080606070605080707070909080a0c"
            "140d0c0b0b0c1912130f141d1a1f1e1d1a1c1c20242e2720222c231c1c2837292c30313434341f27"
            "393d38323c2e333432ffc0000b080001000101011100ffc4001f0000010501010101010100000000"
            "000000000102030405060708090a0bffc400b5100002010303020403050504040000017d01020300"
            "041105122131410613516107227114328191a1082342b1c11552d1f02433627282090a161718191a"
            "25262728292a3435363738393a434445464748494a535455565758595a636465666768696a737475"
            "767778797a838485868788898a92939495969798999aa2a3a4a5a6a7a8a9aab2b3b4b5b6b7b8b9ba"
            "c2c3c4c5c6c7c8c9cad2d3d4d5d6d7d8d9dae1e2e3e4e5e6e7e8e9eaf1f2f3f4f5f6f7f8f9faffda"
            "0008010100003f00fbd3ffd9")
        with open(p, "wb") as f:
            f.write(jpg)
        r = subprocess.run(["exiftool", "-q", "-overwrite_original", "-Make=Acme",
                            "-GPSLatitude=43.5", p], capture_output=True)
        if r.returncode != 0:
            self.skipTest("exiftool could not write")
        self.assertIn("image-metadata", self.cats(p))


class TestOutputAndGit(Base):
    def test_never_prints_secret(self):
        secret = J(["alice", "@", "uni", ".ca"])
        self.put("f.txt", "x " + secret + "\n")
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            code = lc.main(["--words", self.words, self.root])
        self.assertEqual(1, code)
        self.assertNotIn(secret, out.getvalue())
        self.assertIn("email", out.getvalue())

    def test_hidden_file_name(self):
        self.put("zorblax-notes.txt", "x\n")
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            lc.main(["--words", self.words, self.root])
        self.assertNotIn("zorblax", out.getvalue().lower())

    @unittest.skipUnless(shutil.which("git"), "git missing")
    def test_gitignored_skipped(self):
        subprocess.run(["git", "init", "-q", self.root], check=True)
        self.put(".gitignore", "ignored.txt\n")
        self.put("ignored.txt", CASES["email"] + "\n")
        self.assertEqual(set(), self.cats())
        self.put("kept.txt", CASES["email"] + "\n")
        self.assertIn("email", self.cats())


# ---------------------------------------------------------------- hardening: hooks, archives, new classes
NEW_CASES = {
    "mac-address": [J(["esp_mac = \"24:6F", ":28:A1:B2:C3\""]), J(["chip id 0x246F", "28A1B2C3"])],
    "device-serial": [J(["Serial\t\t: 0000", "0000b4e7c3a1"])],
    "phone": [J(["Call (226) ", "448-9173 now"]), J(["tech 519.", "824.4120 ext 1"])],
    "gps": [J(["{\"la", "t\": 43.5327, \"lon\": -80.2262}"]), J(["at 43.", "53,-80.22 (lab)"])],
    "student-number": [J(["Student ID: 10", "98765"]), J(["ENGG6090_A1_", "10", "98765.pdf"])],
    "campus-login": [J(["user: UOGU", "ELPH\\jsm", "ith01"]), J(["Lo", "g in as jsm", "ith01 with your uogu", "elph account"])],
    "mdns-name": [J(["open http://jdoes-", "imac.lo", "cal:8080"])],
    "email": [J(["jsm", "ith01 [", "at] uogu", "elph [dot] ca"]), J(["jsm", "ith01 ", "at uogu", "elph dot ca"]),
              J(["see jane", "@", "uni.md"])],
    "key-or-token": [J(["aws_secret_", "access_key = wJalrXUtnFEMI/K7MDENG/bPxRfiCYzEXAMPLEKY"]),
                     J(["id = AS", "IAZ7Q4R2M8N5K3P6TW"]), J(["k = \"AI", "zaSyB7mW2xR9tL4vN8kP3zH6yJ1cB5fG0dSa1\""]),
                     J(["os.getenv(\"K\", \"sk-", "proj-Q7mW2xR9tL4vN8kP3zH6yJ1cB5fG0dSa\")"]),
                     J(["-----BEGIN PGP ", "PRIVATE KEY BLOCK-----"]),
                     J(["token: gh", "p_", "R8kQ2vN7wL3pZ9mT4yH6bJ1cF5gD0sXaE2uK  # repl", "ace with your own"])],
    "wifi": [J(["ap.add_argument(\"--ss", "id\", default=\"Janes Phone\")"]), J(["SSID=\"\x24{SS", "ID:-Janes Phone}\""]),
             J(["WIFI_SS", "ID=JanesHotspot"]), J(["ss", "id: JanesHotspot  # repl", "ace with your network"])],
    "home-path": [J(["export W=/ho", "me/jdoe"]), J(["saved to c:\\us", "ers\\jdoe\\x.csv"]),
                  J(["cad = \"C:/Us", "ers/jdoe/x.step\""]), J(["copy from ~jd", "oe/robot"])],
    "private-ip": [J(["listen [fd12:", "3456:789a::42]:8000"])],
    "machine-name": [J(["tailscale up --host", "name=jdoes-macbook"])],
    "internal-note": [J(["Per CONTR", "ACT-W2.md"]), J(["from MARK", "-FILL.md"]), J(["the scratch", "pad folder"]),
                      J(["// fix wa", "ve 3: aim"]), J(["H1 (wa", "ve 7): gate"]), J(["see the lead ", "brief"]),
                      J(["the arm agent ", "owns it"]), J(["the audi", "tor's proof tests"]),
                      J(["plans in _submission", "-work/plans"]), J(["see the hand-", "off notes"])],
    "agent-wording": [J(["The age", "nt wrote this section."])],
}
NEW_PASS = [
    "The lead screw and lead-acid cells; turn lead 140 ms.", "a square wave 5 V and a sine wave 2 Hz",
    "hand-off of the robot to the TA", J(["Sampling follows Cla", "ude Shannon (1949)."]),
    "Use spacer w2-m3 and w3-m4 from the BOM.", "BRIEF: one-page summary of the run.", "A legion of small fixes.",
    J(["Tailscale uses 100.", "64.0.0 to 100.", "127.255.255."]), J(["Firmware 1.2.3.4 and tool 10.", "4.2.1 were used."]),
    "230142,99.435,step,3,2500,1970 1585 2407 850 937 1100", J(["icon", "@", "2x.png"]),
    J(["ssh pi", "@g5-robot.lo", "cal"]), J(["echo \"$NAME.lo", "cal\""]), J(["logs in /ho", "me/robot/x and /ho", "me/pi/"]),
    "Run started 23:28:00, MAC layer retries 3.", "threading.local()",
    # values made at run time carry nothing key-shaped in the file, so they need no marker
    "ssh-keygen -q -t ed25519 -N '' -C ta -f \"$T/ta_key\"", "echo \"ssh-ed25519 $BODY ta\" >\"$HK\"",
    "printf 'psk=%s\\n' \"$PSK\" >\"$T/w.nmconnection\"", "password=\"$PW\"", "token=\"$(cat \"$T/tok\")\"",
    "KEY_TYPE=ssh-ed25519",
]


class TestHardening(Base):
    def test_new_categories(self):
        for cat, lines in NEW_CASES.items():
            for line in lines:
                with self.subTest(cat=cat, line=line):
                    p = self.put("f.txt", "ok line\n" + line + "\n")
                    self.assertIn(cat, self.cats(p))

    def test_engineering_and_doc_words_pass(self):
        for line in NEW_PASS:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                self.assertEqual(set(), self.cats(p))

    def test_word_edges_letters_and_digits(self):
        for line in ["ENGG6090_A1_zorblax_1234.pdf", "ZORBLAX_HOME = 1", "report_zorblax = 2"]:
            with self.subTest(line=line):
                p = self.put("f.txt", line + "\n")
                self.assertIn("private-word", self.cats(p))
        p = self.put("f.txt", "zorblaxian zorblax2\n")
        self.assertNotIn("private-word", self.cats(p))

    def test_containers_and_encodings(self):
        leak = CASES["private-ip"] + "\n"
        with open(os.path.join(self.root, "u16.txt"), "wb") as f:
            f.write(leak.encode("utf-16"))
        with open(os.path.join(self.root, "log.txt.gz"), "wb") as f:
            f.write(gzip.compress(leak.encode()))
        inner = io.BytesIO()
        with zipfile.ZipFile(inner, "w") as z:
            z.writestr("config.toml", leak)
        with zipfile.ZipFile(os.path.join(self.root, "m.zip"), "w") as z:
            z.writestr("Makefile", leak)
            z.writestr("inner.zip", inner.getvalue())
        with zipfile.ZipFile(os.path.join(self.root, "s.ods"), "w") as z:
            z.writestr("content.xml", "<x>" + leak + "</x>")
        tb = io.BytesIO()
        with tarfile.open(fileobj=tb, mode="w:gz") as t:
            info = tarfile.TarInfo("cfg.toml")
            info.size = len(leak)
            t.addfile(info, io.BytesIO(leak.encode()))
        with open(os.path.join(self.root, "b.tar.gz"), "wb") as f:
            f.write(tb.getvalue())
        with open(os.path.join(self.root, "big.csv"), "w") as f:
            f.write("0.000,1.000,2.000\n" * (17 * 1024 * 1024 // 18 + 10))
            f.write(leak)
        hits = lc.scan([self.root], words_file=self.words, allow_file=os.path.join(self.d, "none.txt"),
                       warn=lambda m: None)
        got = {h.path.split(os.sep)[-1] for h in hits if h.category == "private-ip"}
        for want in ["u16.txt", "log.txt.gz", "m.zip!Makefile", "m.zip!inner.zip!config.toml",
                     "s.ods!content.xml", "b.tar.gz!cfg.toml", "big.csv"]:
            self.assertIn(want, got)
        self.assertTrue(any(h.path.endswith("big.csv") and h.line > 900000 for h in hits))

    def test_symlink_target_text(self):
        os.symlink(J(["/Us", "ers/jdoe/notes.md"]), os.path.join(self.root, "link"))
        self.assertIn("home-path", self.cats())

    def test_allow_hash_is_one_value(self):
        a, b = J(["addr 192.", "168.4.20"]), J(["addr 192.", "168.4.21"])
        p = self.put("f.txt", a + "\n")
        allow = os.path.join(self.d, "allow.txt")
        vh = lc.value_hash(J(["192.", "168.4.20"]))
        with open(allow, "w") as f:
            f.write("f.txt\tprivate-ip\t%s\n*\t*\n" % vh)
        run = lambda: {h.category for h in lc.scan([p], words_file=self.words, allow_file=allow,
                                                    warn=lambda m: None)}
        with contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(set(), run())
            self.put("f.txt", a + "\n" + b + "\n")
            self.assertIn("private-ip", run())         # another value in the same file still fires
            secret = J(["ps", "k=", "Tr0ub4dor3horse"])
            self.put("f.txt", secret + "\n")
            with open(allow, "w") as f:
                f.write("f.txt\tsecret-value\t%s\n" % lc.value_hash(secret))
            self.assertIn("secret-value", run())       # never silenced, even by an exact hash

    def test_require_words(self):
        p = self.put("f.txt", "fine\n")
        old = os.environ.get("LEAK_CHECK_WORDS")
        os.environ["LEAK_CHECK_WORDS"] = os.path.join(self.d, "missing.txt")
        try:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()) as err:
                self.assertEqual(2, lc.main(["--require-words", p]))
                self.assertIn("LEAK_CHECK_WORDS", err.getvalue())
                self.assertEqual(0, lc.main(["--quiet", p]))      # plain run keeps the warning only
        finally:
            if old is None:
                del os.environ["LEAK_CHECK_WORDS"]
            else:
                os.environ["LEAK_CHECK_WORDS"] = old


@unittest.skipUnless(shutil.which("git"), "git missing")
class TestGitModes(Base):
    def git(self, *a, cwd=None):
        env = dict(os.environ, GIT_CONFIG_GLOBAL=os.devnull, GIT_AUTHOR_NAME="t", GIT_COMMITTER_NAME="t",
                   GIT_AUTHOR_EMAIL="t@example.invalid", GIT_COMMITTER_EMAIL="t@example.invalid")
        return subprocess.run(["git"] + list(a), cwd=cwd or self.root, env=env, check=True,
                              capture_output=True, text=True).stdout

    def main(self, argv, stdin=""):
        with contextlib.redirect_stdout(io.StringIO()) as out, contextlib.redirect_stderr(io.StringIO()) as err, \
                unittest.mock.patch("sys.stdin", io.StringIO(stdin)):
            code = lc.main(["--words", self.words, "--quiet"] + argv)
        return code, out.getvalue(), err.getvalue()

    def setUp(self):
        super().setUp()
        self.git("init", "-q", "-b", "main")
        self.put("README.md", "demo\n")
        self.git("add", "-A")
        self.git("commit", "-q", "-m", "base")

    def test_staged_content_not_work_tree(self):
        self.put("a.yaml", "token: " + J(["gh", "p_", "a" * 36]) + "\n")
        self.git("add", "a.yaml")
        self.put("a.yaml", "token: none\n")                       # work file cleaned after staging
        self.assertEqual(1, self.main(["--staged", self.root])[0])
        self.git("reset", "-q")
        self.put("clean.md", "fine\n")
        self.git("add", "clean.md")
        self.put("untracked.md", CASES["private-ip"] + "\n")     # not staged: not this commit's business
        self.assertEqual(0, self.main(["--staged", self.root])[0])

    def test_staged_file_name_and_symlink(self):
        self.put(J(["jsm", "ith01", "@", "uogu", "elph", ".ca.md"]), "ok\n")
        os.symlink(J(["/Us", "ers/jdoe/notes.md"]), os.path.join(self.root, "link"))
        self.git("add", "-A")
        code, out, _ = self.main(["--staged", self.root])
        self.assertEqual(1, code)
        self.assertIn("home-path (symlink target)", out)
        self.assertNotIn(J(["jsm", "ith01"]), out)

    def test_pre_push_scans_history(self):
        remote = os.path.join(self.d, "remote.git")
        self.git("init", "-q", "--bare", "-b", "main", remote, cwd=self.d)
        self.git("remote", "add", "origin", remote)
        self.git("push", "-q", "origin", "main")
        base = self.git("rev-parse", "HEAD").strip()
        self.put("a.md", CASES["private-ip"] + "\n")
        self.git("add", "a.md")
        self.git("commit", "-q", "-m", "leak")
        self.put("a.md", "fine\n")
        self.git("add", "a.md")
        self.git("commit", "-q", "-m", "remove")
        head = self.git("rev-parse", "HEAD").strip()
        line = "refs/heads/main %s refs/heads/main %s\n" % (head, base)
        self.assertEqual(1, self.main(["--pre-push", "origin", self.root], line)[0])
        new = "refs/heads/feature %s refs/heads/feature %s\n" % (head, "0" * 40)
        self.assertEqual(1, self.main(["--pre-push", "origin", self.root], new)[0])
        clean = "refs/heads/main %s refs/heads/main %s\n" % (base, base)
        self.assertEqual(0, self.main(["--pre-push", "origin", self.root], clean)[0])

    def test_attribution_trailer_in_commit_message_fires(self):
        remote = os.path.join(self.d, "remote.git")
        self.git("init", "-q", "--bare", "-b", "main", remote, cwd=self.d)
        self.git("remote", "add", "origin", remote)
        self.git("push", "-q", "origin", "main")
        base = self.git("rev-parse", "HEAD").strip()
        trailer = J(["Co-Authored-By: Cla", "ude Opus 5.5 <noreply", "@anthropic.com>"])

        def push_code(message):
            self.put("a.md", message[:8] + "\n")
            self.git("add", "a.md")
            self.git("commit", "-q", "-m", message)
            head = self.git("rev-parse", "HEAD").strip()
            line = "refs/heads/main %s refs/heads/main %s\n" % (head, base)
            return self.main(["--pre-push", "origin", self.root], line)

        code, out, _ = push_code("Fix the drive gains\n\n" + trailer)
        self.assertEqual(1, code)                                   # the trailer line: fires
        self.assertIn("agent-wording", out)
        self.git("reset", "-q", "--hard", base)
        code, out, _ = push_code("Fix the drive gains\n")
        self.assertEqual(0, code, out)                              # same commit without it: clean
        p = self.put("t.md", trailer + "\n")
        self.assertIn("agent-wording", self.cats(p))                # same line inside a file: fires

    def test_guard_files_announced(self):
        os.makedirs(os.path.join(self.root, "tools", "leak-check"))
        self.put(os.path.join("tools", "leak-check", "allow.txt"), "# none\n")
        self.git("add", "-A")
        code, _, err = self.main(["--staged", self.root])
        self.assertEqual(0, code)
        self.assertIn("tools/leak-check/allow.txt", err)


if __name__ == "__main__":
    unittest.main()
