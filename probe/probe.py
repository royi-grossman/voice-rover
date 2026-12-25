"""Temporary: sensor rates at the subscribers over SIM_SECONDS of simulation."""
import collections, glob, json, os, re, signal, subprocess, sys, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data as Q
from sensor_msgs.msg import CameraInfo, LaserScan, PointCloud2
from apriltag_msgs.msg import AprilTagDetectionArray

SIM_SECONDS = float(os.environ.get("SIM_SECONDS", 60))


def drops():
    owner = {}
    for fd in glob.glob("/proc/[0-9]*/fd/*"):
        try:
            m = re.match(r"socket:\[(\d+)\]", os.readlink(fd))
            if m:
                owner[m[1]] = open(f"/proc/{fd.split('/')[2]}/comm").read().strip()
        except OSError:
            pass
    out = collections.Counter()
    for line in open("/proc/net/udp").read().splitlines()[1:]:
        f = line.split()
        out[owner.get(f[9], "?")] += int(f[12])
    return out


def console(stop, got):
    import tornado.ioloop, tornado.websocket
    async def run():
        ws = await tornado.websocket.websocket_connect("ws://127.0.0.1:9090", max_message_size=50_000_000)
        for topic in ["/camera/image_raw/compressed", "/scan", "/map", "/tf"]:
            await ws.write_message(json.dumps({"op": "subscribe", "topic": topic}))
        while not stop.is_set():
            m = await ws.read_message()
            if m is None:
                return
            if "/compressed" in m[-400:] or "/compressed" in m[:400]:
                got["console_image"] += 1
    import asyncio
    try:
        asyncio.run(run())
    except Exception as e:
        print("console:", e, flush=True)


def cpu():
    return int(re.search(r"usage_usec (\d+)", open("/sys/fs/cgroup/cpu.stat").read())[1]) * 1e-6


def main():
    label = sys.argv[1]
    log = open(f"/tmp/{label}.log", "w")
    sim = subprocess.Popen(["ros2", "launch", "rover_bringup", "rover.launch.py", "speech:=false"],
                           stdout=log, stderr=log, start_new_session=True)
    rclpy.init()
    n = Node("probe", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
    got = collections.Counter()
    for topic, kind in [("/camera/camera_info", CameraInfo), ("/scan", LaserScan),
                        ("/camera/points", PointCloud2), ("/detections", AprilTagDetectionArray)]:
        n.create_subscription(kind, topic, lambda m, t=topic: got.update([t]), Q)
    now = lambda: n.get_clock().now().nanoseconds * 1e-9
    limit = time.time() + 180
    while now() < 25 and time.time() < limit:
        rclpy.spin_once(n, timeout_sec=0.2)
    stop = threading.Event()
    threading.Thread(target=console, args=(stop, got), daemon=True).start()
    c0 = cpu(); d0 = drops(); got.clear(); t0, w0 = now(), time.time()
    while now() < t0 + SIM_SECONDS and time.time() < w0 + 240:
        rclpy.spin_once(n, timeout_sec=0.2)
    span, wall = now() - t0, time.time() - w0
    d1 = drops(); stop.set()
    text = open(f"/tmp/{label}.log").read()
    print(json.dumps({"label": label, "sim_s": round(span, 1), "rtf": round(span / wall, 2),
        "hz_sim": {k: round(v / max(span, 1), 2) for k, v in sorted(got.items())},
        "shm_mb": int(subprocess.run("du -sm /dev/shm", shell=True, capture_output=True, text=True).stdout.split()[0]),
        "mem_mb": int(open("/sys/fs/cgroup/memory.current").read()) >> 20, "cpu_s": round((cpu() - c0) / span, 2),
        "udp_sockets": len(open("/proc/net/udp").readlines()) - 1,
        "udp_drops": {k: d1[k] - d0[k] for k in sorted(d1) if d1[k] - d0[k]},
        "sync_warnings": text.count("do not appear to be synchronized"),
        "exits": re.findall(r"\[ERROR\].*process has died.*", text)[:5]}), flush=True)
    os.killpg(sim.pid, signal.SIGINT)
    try:
        sim.wait(25)
    except subprocess.TimeoutExpired:
        os.killpg(sim.pid, signal.SIGKILL)
    subprocess.run("pkill -9 -f '^gz sim|^/opt/ros|^/colcon/install|gz-sim' ; sleep 2", shell=True)
    os._exit(0)


main()
