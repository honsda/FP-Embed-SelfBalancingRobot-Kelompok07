import sys
sys.path.insert(0, ".")
import sim_leak2 as L

CASES = [("nom", {}), ("torque.7", dict(torque=0.7)),
         ("cg1.3", dict(cg=1.3)), ("mass1.3", dict(mass=1.3))]


def go(tag, **kw):
    tau = kw.pop("tau", 0.35)
    bad = []
    worst = 0.0
    for nm, mis in CASES:
        for d, th0 in ((0.012, 2.0), (0.025, 2.0), (0.012, 8.0)):
            r = L.run(0.055 if False else kw.pop("kp", 0.055), 0.030,
                      kw.get("kd", 0.006), tau,
                      delay=d, th0=th0, mis=mis, secs=15.0,
                      comp=kw.get("comp", False), gate=kw.get("gate", False),
                      kick=kw.get("kick", 0.10))
            if r["fell"]:
                bad.append("%s/%dms/%gdeg" % (nm, d * 1000, th0))
            else:
                worst = max(worst, r["rms_deg"])
    print("%-40s falls=%d %-28s worst_rms=%.2f"
          % (tag, len(bad), ",".join(bad)[:28], worst))


print("no compensation, fixed tau (plain complementary filter):")
for kp in (0.045, 0.055, 0.065):
    for tau in (0.10, 0.20, 0.35):
        go("kp=%.3f tau=%.2f" % (kp, tau), kp=kp, tau=tau)
