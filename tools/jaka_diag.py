"""JAKA robot connection check (read-only: sends status questions only, nothing that moves or powers the robot).

    python jaka_diag.py            (asks for the robot address, default 10.5.5.100)
    python jaka_diag.py 10.5.5.100

Close the JAKA Weld app and the Quest app first: the robot accepts one client on port 10001.
Writes jaka_diag_result.txt next to this file.
"""
import os, socket, subprocess, sys, time

LINES = []
def log(s=""):
    print(s); LINES.append(s)

def split_json(buf):
    """Returns (list of complete JSON objects, rest)."""
    out, depth, start, in_str, esc = [], 0, -1, False, False
    last = 0
    for i, c in enumerate(buf):
        if in_str:
            if esc: esc = False
            elif c == "\\": esc = True
            elif c == '"': in_str = False
        elif c == '"': in_str = True
        elif c == "{":
            if depth == 0: start = i
            depth += 1
        elif c == "}" and depth > 0:
            depth -= 1
            if depth == 0: out.append(buf[start:i + 1]); last = i + 1
    return out, buf[last:]

def connect(ip, port, timeout=3.0):
    t = time.time()
    try:
        s = socket.create_connection((ip, port), timeout)
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        log(f"  port {port}: OPEN ({(time.time() - t) * 1000:.0f} ms)")
        return s
    except Exception as e:
        log(f"  port {port}: FAILED - {e}")
        return None

def read_replies(s, want, timeout):
    """Reads until `want` JSON objects arrived or the time is up. Returns [(ms, text)]."""
    got, buf, t0 = [], "", time.time()
    s.settimeout(0.05)
    while len(got) < want and time.time() - t0 < timeout:
        try:
            d = s.recv(65536)
            if not d: log("  (robot closed the connection)"); break
            buf += d.decode("utf-8", "replace")
            objs, buf = split_json(buf)
            got += [((time.time() - t0) * 1000, o) for o in objs]
        except socket.timeout:
            pass
        except Exception as e:
            log(f"  (read error: {e})"); break
    return got

def cmd(name): return '{"cmdName":"%s"}' % name

def main():
    ip = sys.argv[1] if len(sys.argv) > 1 else (input("Robot address [10.5.5.100]: ").strip() or "10.5.5.100")
    log(f"JAKA connection check  {time.strftime('%Y-%m-%d %H:%M:%S')}  robot {ip}")

    log("\n[1] This computer's network")
    try:
        out = subprocess.run("ipconfig" if os.name == "nt" else "ip -4 addr", shell=True, capture_output=True, text=True, timeout=10).stdout
        for l in out.splitlines():
            if any(k in l for k in ("IPv4", "Subnet", "adapter", "inet ")): log("  " + l.strip())
    except Exception as e:
        log(f"  (could not list: {e})")

    log("\n[2] Ping")
    try:
        r = subprocess.run(["ping", "-n" if os.name == "nt" else "-c", "2", ip], capture_output=True, text=True, timeout=15)
        log("  " + ("replies received" if r.returncode == 0 else "NO reply to ping (some networks block ping; see port tests)"))
    except Exception as e:
        log(f"  (ping failed to run: {e})")

    log("\n[3] Ports")
    for p in (10004, 10000):
        s = connect(ip, p)
        if s: s.close()
    c = connect(ip, 10001)
    if not c:
        log("\nRESULT: cannot open port 10001. Wrong address, wrong network, or the cabinet is not ready.")
        return

    log("\n[4] One question at a time (how the Weld app talks)")
    names = ["get_version", "get_robot_state", "get_joint_pos", "get_tcp_pos", "get_port10000_delay_ms", "get_control_source",
             "get_auto_manual_mode", "get_curr_tool_id", "get_curr_user_id", "get_curr_tool_offset", "get_dh_param",
             "emergency_stop_status", "protective_stop_status", "is_in_servomove"]
    one_ok = 0
    for n in names:
        try:
            c.sendall(cmd(n).encode())
        except Exception as e:
            log(f"  {n}: SEND FAILED - {e}"); break
        r = read_replies(c, 1, 3.0)
        if r: one_ok += 1; log(f"  {n}: {r[0][0]:.0f} ms  {r[0][1][:400]}")
        else: log(f"  {n}: NO REPLY in 3 s")

    log("\n[5] Three questions sent together in one packet (how the Quest app talks)")
    c.sendall((cmd("get_joint_pos") + cmd("get_tcp_pos") + cmd("get_robot_state")).encode())
    r = read_replies(c, 3, 3.0)
    together = len(r)
    log(f"  replies: {together} of 3")
    for ms, o in r: log(f"    {ms:.0f} ms  {o[:160]}")

    log("\n[6] 20 questions, one every 40 ms, without waiting for answers")
    for _ in range(20):
        c.sendall(cmd("get_joint_pos").encode()); time.sleep(0.04)
    r = read_replies(c, 20, 3.0)
    rapid = len(r)
    log(f"  replies: {rapid} of 20")
    c.close()

    log("\n[7] Fresh connection, questions sent the instant it opens (Quest app start-up)")
    time.sleep(0.5)
    c = connect(ip, 10001)
    fresh = 0
    if c:
        c.sendall((cmd("get_joint_pos") + cmd("get_tcp_pos") + cmd("get_robot_state")).encode())
        c.sendall(cmd("get_version").encode())
        r = read_replies(c, 4, 3.0)
        fresh = len(r)
        log(f"  replies: {fresh} of 4")
        for ms, o in r: log(f"    {ms:.0f} ms  {o[:160]}")
        c.close()

    log("\n[8] Status stream on port 10000 (listening 6 s)")
    s = connect(ip, 10000)
    if s:
        r = read_replies(s, 10**9, 6.0)
        s.close()
        if not r: log("  nothing received in 6 s")
        else:
            gaps = [r[i][0] - r[i - 1][0] for i in range(1, len(r))]
            log(f"  {len(r)} messages, first after {r[0][0]:.0f} ms, " + (f"about {sum(gaps) / len(gaps):.0f} ms apart, " if gaps else "") +
                f"{len(r[0][1])} characters each")
            log(f"  has joint positions: {'joint_actual_position' in r[0][1]}   has TCP: {'actual_position' in r[0][1]}")
            log("  start: " + r[0][1][:300])

    log("\nRESULT")
    log(f"  one at a time: {one_ok} of {len(names)} answered")
    log(f"  sent together: {together} of 3     rapid: {rapid} of 20     fresh connection: {fresh} of 4")
    if one_ok and (together < 3 or rapid < 18 or fresh < 4):
        log("  -> The robot answers single questions but drops ones sent close together. That is why the Quest app fails.")
    elif one_ok:
        log("  -> The robot answers in every pattern from this computer. The Quest app's fault is elsewhere (send log.txt).")
    else:
        log("  -> The robot accepted the connection but answered nothing. Is another app connected to it?")

if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        log(f"\nSTOPPED: {e}")
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jaka_diag_result.txt")
    open(path, "w", encoding="utf-8").write("\n".join(LINES) + "\n")
    print("\nSaved: " + path)
    if os.name == "nt": input("Press Enter to close")
