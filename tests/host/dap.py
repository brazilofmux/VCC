# What Visual Studio Code says to VCC's debug server, for tests/dap.sh:
#   dap.py EMULATOR DIRECTORY CPU       vcc-headless or vcc-sdl
# with main.asm, main.bin and main.lst of docs/debugging/Example.md there.
import base64, json, os, re, socket, subprocess, sys, time

emulator, work, cpu = sys.argv[1:]
work = os.path.abspath(work)
window = "sdl" in os.path.basename(emulator)
name = f"cpu {cpu}" + (", vcc-sdl" if window else "")
rom = os.path.expanduser("~/roms/coco3.rom")
asm = work + "/main.asm"


# The server gives C:\\x\\y as c:/x/y
def path(name):
    return re.sub("^[A-Z]:", lambda m: m[0].lower(), name.replace("\\", "/"))


def check(what, got, want):
    if got != want:
        sys.exit(f"  FAIL: {name}: {what}: {got}, want {want}")


# On Windows only a real window can be closed from here
no_window = {} if os.name == "nt" else {"SDL_VIDEODRIVER": "dummy"}


def start(frames):
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    ini = f"{work}/{cpu}{window:d}.ini"
    with open(ini, "w") as f:
        f.write(f"[CPU]\nCpuType={cpu}\n[Misc]\nExternalBasicImage={rom}\nCartAutoStart=0\n"
                f"[Debug]\nPort={port}\n")
    log = open(f"{work}/{cpu}{window:d}.log", "w")
    vcc = subprocess.Popen([emulator, "-z", rom, str(frames)], stdout=log, stderr=log,
                           env={**os.environ, "VCC_INI": ini, "VCC_FRAMESKIP": "50",
                                "SDL_AUDIODRIVER": "dummy", **no_window})
    return vcc, port


class Session:
    def __init__(self, port):
        for _ in range(100):
            try:
                self.s = socket.create_connection(("127.0.0.1", port), timeout=20)
                break
            except OSError:
                time.sleep(0.1)
        else:
            sys.exit(f"  FAIL: {name}: no debug server")
        self.f = self.s.makefile("rb")
        self.seq = 0
        self.events = []

    def read(self):
        length = 0
        while (line := self.f.readline()) != b"\r\n":
            if not line:
                raise EOFError
            if line.startswith(b"Content-Length:"):
                length = int(line[15:])
        return json.loads(self.f.read(length))

    def ask(self, command, **arguments):
        self.seq += 1
        body = json.dumps({"seq": self.seq, "type": "request", "command": command,
                           "arguments": arguments}).encode()
        self.s.sendall(b"Content-Length: %d\r\n\r\n%s" % (len(body), body))
        while True:
            m = self.read()
            if m["type"] == "event":
                self.events.append(m)
            elif m["request_seq"] == self.seq:
                check(command, m["success"], True)
                return m.get("body", {})

    def event(self, name):
        while not any(e["event"] == name for e in self.events):
            m = self.read()
            if m["type"] == "event":
                self.events.append(m)
        self.events = [e for e in self.events if e["event"] != name]

    def attach(self, breakpoints=(), **arguments):
        self.ask("initialize")
        self.event("initialized")
        self.ask("attach", listings=[work + "/main.lst"], **arguments)
        self.breakpoints(*breakpoints)
        self.ask("configurationDone")

    def breakpoints(self, *lines):
        got = self.ask("setBreakpoints", source={"path": asm},
                       breakpoints=[{"line": n} for n in lines])
        check("breakpoints", [b["verified"] for b in got["breakpoints"]], [True] * len(lines))

    def registers(self):
        return {v["name"]: v["value"] for v in self.ask("variables", variablesReference=2)["variables"]}

    def lines(self):
        return [f["line"] for f in self.ask("stackTrace", threadId=1)["stackFrames"]]

    # Go on in this way: the lines of the call stack at the next stop
    def go(self, how):
        self.ask(how, threadId=1)
        self.event("stopped")
        return self.lines()

    # The same from a breakpoint. The CPU may take an interrupt before the
    # instruction there, and comes back to the breakpoint after it
    def leave(self, how):
        before = self.lines()
        after = self.go(how)
        return self.go(how) if after == before else after


vcc, port = start(100000000)
try:
    # The example of the guide
    d = Session(port)
    d.attach([40], program=work + "/main.bin", entryPoint="$2000", reset=True)
    d.event("stopped")
    check("entry", (d.registers()["PC"], d.lines()[:1]), ("$2000", [3]))
    check("source", d.ask("stackTrace", threadId=1)["stackFrames"][0]["source"]["path"], path(asm))
    check("continue to the breakpoint", d.go("continue")[:2], [40, 5])
    check("step over", (d.leave("next")[:2], d.registers()["X"]), ([41, 5], "$0402"))
    check("step out", d.go("stepOut")[:1], [6])
    check("step over a call with a breakpoint in it", d.go("next")[:2], [40, 6])
    d.breakpoints()
    check("step out again", d.go("stepOut")[:1], [7])
    check("step over a call", d.go("next")[:1], [8])
    check("step into a call", d.go("stepIn")[:2], [40, 8])
    check("watch a byte", d.ask("evaluate", context="watch", expression="b color")["result"], "$8F")
    check("watch a word", d.ask("evaluate", context="watch", expression="table")["result"], "$0402")
    stack = d.ask("variables", variablesReference=3)["variables"]
    check("stack", stack[0]["value"][:6], "r$200F")
    shot = d.ask("capture")
    check("screenshot", (shot["width"], shot["height"], len(base64.b64decode(shot["screenshot"]))),
          (640, 480, 640 * 480 * 4))
    check("6309 registers", "MD" in d.registers(), False)     # not in native mode
    d.ask("disconnect")

    # Typed in, and stopped at the entry point of what BASIC runs
    d = Session(port)
    d.attach(entryPoint="$3000", reset=True,
             paste="10 DATA 18,18,57\n"
                   "20 FORI=0TO2:READA:POKE12288+I,A:NEXT\n"
                   "30 EXEC12288\nRUN\n")
    d.event("stopped")
    check("entry of the pasted program", d.registers()["PC"], "$3000")
    check("one instruction", (d.ask("stepIn"), d.event("stopped"), d.registers()["PC"])[2], "$3001")

    # The client goes without a word, with the CPU stopped. That resets the
    # machine; once BASIC is up, the next one loads a program without a reset
    d.f.close(); d.s.close()
    d = Session(port)
    time.sleep(2)
    d.attach([13], program=work + "/main.bin")
    d.event("stopped")
    check("no reset", d.lines()[:1], [13])
    d.ask("disconnect")
finally:
    vcc.kill()

# The emulator ends with a client still there. With a window it is closed, with
# the CPU stopped (SDL makes that of SIGTERM)
vcc, port = start(100000)
d = Session(port)
d.attach([40] if window else [], program=work + "/main.bin", reset=True)
if window:
    d.event("stopped")
    if os.name == "nt":
        subprocess.run(["taskkill", "/PID", str(vcc.pid)], stdout=subprocess.DEVNULL)
    else:
        vcc.terminate()
try:
    check("exit", vcc.wait(60), 0)
except subprocess.TimeoutExpired:
    vcc.kill()
    sys.exit(f"  FAIL: {name}: hung at the end")
print(f"  ok: {name}")
