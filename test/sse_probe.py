import sys, time, json, urllib.request, collections, base64, math
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 6
r = urllib.request.urlopen("http://127.0.0.1:8080/api/stream", timeout=20)
print("content-type:", r.headers.get("Content-Type"), "cache:", r.headers.get("Cache-Control"), "xab:", r.headers.get("X-Accel-Buffering"))
t0 = time.time(); ev = None; counts = collections.Counter(); first = {}; last = {}; times = collections.defaultdict(list)
while time.time() - t0 < dur:
    line = r.readline().decode("utf-8").rstrip("\n")
    if line.startswith("event:"): ev = line[6:].strip()
    elif line.startswith("data:"):
        d = json.loads(line[5:]); counts[ev] += 1; times[ev].append(time.time()); first.setdefault(ev, d); last[ev] = d
    elif line.startswith(":"): counts["ping"] += 1
el = time.time() - t0
print("elapsed %.1f" % el, dict(counts))
for k, ts in times.items():
    if len(ts) > 2: print("  %s rate %.2f Hz" % (k, (len(ts)-1)/(ts[-1]-ts[0])))
if "state" in last:
    s = last["state"]; print("state:", json.dumps(s)[:1500])
if "scan" in last:
    s = last["scan"]; rr = [v for v in s["ranges"] if v is not None]
    print("scan: n=%d valid=%d min=%.3f max=%.3f median=%.3f angle_min=%.3f inc=%.5f range_max=%s frame=%s laser_pose=%s/%s" % (len(s["ranges"]), len(rr), min(rr), max(rr), sorted(rr)[len(rr)//2], s["angle_min"], s["angle_increment"], s["range_max"], s["frame"], s["laser_pose"], s["laser_pose_frame"]))
if "map" in last:
    m = last["map"]; raw = base64.b64decode(m["data_b64"]); c = collections.Counter(raw)
    print("map: %dx%d res=%s origin=%s bytes=%d free=%d occ100=%d unknown=%d" % (m["width"], m["height"], m["resolution"], m["origin"], len(raw), c[0], c[100], c[255]))
if "plan" in last: print("plan:", json.dumps(last["plan"])[:300])
if "log" in counts: print("last logs:"); [None]
