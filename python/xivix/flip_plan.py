"""Plans a backflip: planar whole-body trajectory optimisation with contacts, impact and the real motor limits.

    python -m xivix.flip_plan human out.json

Both legs and both arms move together, so the robot becomes a planar chain: trunk (with head), thighs, shins, feet,
upper arms, forearms. Phases: push with flat feet, flight, impact, landing with flat feet, stand. IPOPT finds the motion
that turns the body once backwards with the least effort. The result is joint keyframes for the firmware.
"""
import json, math, sys
import numpy as np, casadi as ca
from .model import Robot, G
N1, N2, N3 = 26, 26, 24


def chain(size, overrides=None):
    """Lumped planar bodies: mass, com (x, z) in link frame, pitch inertia; joint offsets."""
    r = Robot(size, json.loads(__import__("os").environ.get("XV_OVER", "null"))); g = r.g; L = r.links
    def lump(names, base=None):          # bodies rigidly joined in the plane, given with offsets from the first one's frame
        m = sum(L[n].mass for n, _ in names); c = sum(L[n].mass * (np.array(o) + L[n].com[[0, 2]]) for n, o in names) / m
        return m, c, sum(L[n].inertia[1, 1] + L[n].mass * float(((np.array(o) + L[n].com[[0, 2]] - c)**2).sum()) for n, o in names)
    z = (0., 0.); nk = (0., g["neck_height"]); sh = (0., g["shoulder_height"])
    B = dict(trunk=lump([("trunk", z), ("neck", nk), ("head", (0., g["neck_height"] + g["neck_to_head"])), *[(f"{s}_{n}", z) for s in "lr" for n in ("hip_a", "hip_b")]]),
             thigh=lump([(f"{s}_thigh", z) for s in "lr"]), shin=lump([(f"{s}_shin", z) for s in "lr"]), foot=lump([(f"{s}_{n}", z) for s in "lr" for n in ("ankle", "foot")]),
             uarm=lump([(f"{s}_shoulder", z) for s in "lr"] + [(f"{s}_arm_a", z) for s in "lr"] + [(f"{s}_upper_arm", (g["shoulder_yaw_x"], 0.)) for s in "lr"]),
             farm=lump([(f"{s}_forearm", z) for s in "lr"] + [(f"{s}_hand", (0., -g["forearm"])) for s in "lr"]))
    J = {j.name: j for j in r.joints}; jn = ["l_hip_pitch", "l_knee", "l_ankle_pitch", "l_shoulder_pitch", "l_elbow"]
    return r, g, B, sh, [J[n] for n in jn]


def model(size):
    r, g, B, sh, js = chain(size); q, v = ca.SX.sym("q", 8), ca.SX.sym("v", 8)          # x, z, pitch, hip, knee, ankle, shoulder, elbow
    def rot(a, p): return ca.vertcat(ca.cos(a)*p[0] + ca.sin(a)*p[1], -ca.sin(a)*p[0] + ca.cos(a)*p[1])          # pitch about +y
    o = q[:2]; th = q[2]; hip = th + q[3]; kn = hip + q[4]; an = kn + q[5]; up = th + q[6]; fa = up + q[7]
    pk = o + rot(hip, (0, -g["thigh"])); pa = pk + rot(kn, (0, -g["shin"])); ps = o + rot(th, sh); pe = ps + rot(up, (0, -g["upper_arm"]))
    fr = dict(trunk=(o, th), thigh=(o, hip), shin=(pk, kn), foot=(pa, an), uarm=(ps, up), farm=(pe, fa)); T = V = 0; com = 0; M_ = sum(b[0] for b in B.values()); Ly = 0; parts = []
    for n, (m, c, I) in B.items():
        p = fr[n][0] + rot(fr[n][1], c); pd = ca.jtimes(p, q, v); w = ca.jtimes(fr[n][1], q, v); T += .5*m*ca.dot(pd, pd) + .5*I*w**2; V += m*G*p[1]; com = com + m*p/M_; parts.append((m, p, pd, I*w))
    arm = np.array([2*j.act["armature"] for j in js]); T += .5*ca.dot(arm, v[3:]**2)
    M = ca.hessian(T, v)[0]; h = ca.jtimes(ca.jacobian(T, v).T, q, v) - ca.gradient(T, q) + ca.gradient(V, q)
    foot = ca.vertcat(pa, an); Jf = ca.jacobian(foot, q)                 # ankle x, z and sole pitch
    f = lambda n, e: ca.Function(n, [q, v], [e]); tp = pa + rot(an, (g["foot_center_x"] + .42*g["foot_length"], -g["ankle_height"])); knee_z = pk[1]; hand = pe + rot(fa, (0, -g["forearm"] - .8*g["hand"])); head = o + rot(th, (0., g["neck_height"] + g["neck_to_head"] + g["head_height"]))
    return r, g, js, f("M", M), f("h", h), f("foot", foot), f("Jf", Jf), f("com", com), f("low", ca.vertcat(knee_z - .07*r.s, o[1] - .13*r.s, hand[1], head[1])), f("tp", tp), f("Jt", ca.jacobian(tp, q))


def plan(size, turn=-2*math.pi, strength=.85, seed=int(__import__("os").environ.get("SEED", "0")), verbose=False, start=None):
    r, g, js, M, h, foot, Jf, com, low, tp, Jt = model(size); s = r.s; ts = math.sqrt(s); op = ca.Opti(); ah = g["ankle_height"]
    S = strength * 2 * np.array([j.act["stall"] for j in js]); W = np.array([j.act["speed"] for j in js]); lo, hi = (np.array([getattr(j, k) for j in js]) + d for k, d in (("lo", .01), ("hi", -.01)))
    heel, toe = g["foot_center_x"] - .42*g["foot_length"], g["foot_center_x"] + .42*g["foot_length"]
    cost = 0; T4 = op.variable(); op.subject_to(op.bounded(.05*ts, T4, .20*ts)); T1, T2, T3 = op.variable(), op.variable(), op.variable(); op.subject_to(op.bounded(.25*ts, T1, .60*ts)); op.subject_to(op.bounded(.40*ts, T2, .75*ts)); op.subject_to(op.bounded(.35*ts, T3, 1.0*ts))
    def limits(q, v, u):
        op.subject_to(op.bounded(lo, q[3:], hi)); op.subject_to(op.bounded(-.98*W, v[3:], .98*W)); op.subject_to(op.bounded(-S, u, S)); op.subject_to(u <= S*(1 - v[3:]/W)); op.subject_to(u >= -S*(1 + v[3:]/W))
    X = []
    def phase(N, T, contact, px=None):
        nonlocal cost; Q, V, U, F = op.variable(8, N+1), op.variable(8, N+1), op.variable(5, N), op.variable(3, N) if contact else None; dt = T/N
        for k in range(N):
            qm, vm, a = (Q[:, k] + Q[:, k+1])/2, (V[:, k] + V[:, k+1])/2, (V[:, k+1] - V[:, k])/dt; op.subject_to(Q[:, k+1] == Q[:, k] + dt*vm)
            gen = ca.vertcat(ca.DM.zeros(3), U[:, k]); 
            if contact == 2:                     # rolling over the front edge of the soles
                gen = gen + Jt(qm, vm).T @ F[:2, k]; op.subject_to(F[1, k] >= 0); op.subject_to(op.bounded(-.65*F[1, k], F[0, k], .65*F[1, k])); op.subject_to(F[1, k] <= 9*r.mass*G); op.subject_to(F[2, k] == 0)
            elif contact:
                gen = gen + Jf(qm, vm).T @ F[:, k]; Fz = F[1, k]; op.subject_to(Fz >= 0); op.subject_to(op.bounded(-.6*Fz, F[0, k], .6*Fz)); op.subject_to(Fz <= 9*r.mass*G)
                op.subject_to(-F[2, k] >= heel*.9*Fz + ah*F[0, k]); op.subject_to(-F[2, k] <= toe*.9*Fz + ah*F[0, k])          # centre of pressure inside the sole
            op.subject_to(M(qm, vm) @ a + h(qm, vm) == gen); limits(Q[:, k+1], V[:, k+1], U[:, k]); cost += dt*ca.sumsqr(U[:, k]/S) + 1e-4*dt*ca.sumsqr(a[3:]*s)
            if k: cost += 2e-2*ca.sumsqr((U[:, k] - U[:, k-1])/S)
            if contact == 2: op.subject_to(tp(Q[:, k+1], 0) == px); op.subject_to(foot(Q[:, k+1], 0)[2] >= -.002); op.subject_to(foot(Q[:, k+1], 0)[2] <= 1.1)
            elif contact: op.subject_to(foot(Q[:, k+1], 0) == ca.vertcat(px, ah, 0)); cost += 2e-7*ca.sumsqr(F[:2, k]/s**3)/N
            else: op.subject_to(low(Q[:, k+1], 0) >= .03*s)
        X.append((Q, V)); return Q, V, U
    Q1, V1, U1 = phase(N1, T1, 1, 0.); op.subject_to(foot(Q1[:, 0], 0) == ca.vertcat(0, ah, 0)); op.subject_to(V1[:, 0] == 0); op.subject_to(op.bounded(.05, Q1[2, 0], .45)); op.subject_to(Q1[4, 0] >= 1.1); op.subject_to(op.bounded(lo, Q1[3:, 0], hi)); c0 = com(Q1[:, 0], 0); op.subject_to(op.bounded(heel*.4, c0[0], toe*.5))
    Q4, V4, U4 = phase(8, T4, 2, ca.vertcat(toe, 0)); op.subject_to(Q4[:, 0] == Q1[:, -1]); op.subject_to(V4[:, 0] == V1[:, -1])
    Q2, V2, U2 = phase(N2, T2, 0); op.subject_to(Q2[:, 0] == Q4[:, -1]); op.subject_to(V2[:, 0] == V4[:, -1])
    for k in range(3, N2 - 2):
        p = foot(Q2[:, k], 0); op.subject_to(p[1] - .19*s*ca.fabs(ca.sin(p[2]))*0 >= ah + (.02*s if k > 4 else 0))
    xl = op.variable(); op.subject_to(op.bounded(-.6*s, xl, .5*s)); op.subject_to(foot(Q2[:, -1], 0) == ca.vertcat(xl, ah, turn))
    L = op.variable(3); Q3 = None; vp = op.variable(8); qe = Q2[:, -1]; op.subject_to(M(qe, vp) @ (vp - V2[:, -1]) == Jf(qe, vp).T @ L); op.subject_to(Jf(qe, vp) @ vp == 0); op.subject_to(L[1] >= 0); op.subject_to(L[1] <= 1.6*r.mass*ts); op.subject_to(Q2[4, -1] >= .45); op.subject_to(op.bounded(-.7*L[1], L[0], .7*L[1])); cost += 1.*ca.sumsqr(L[:2]/(r.mass*ts))
    # landing uses the same equations with the sole turned by a full circle
    N = N3; Q, V, U, F = op.variable(8, N+1), op.variable(8, N+1), op.variable(5, N), op.variable(3, N); dt = T3/N; op.subject_to(Q[:, 0] == qe); op.subject_to(V[:, 0] == vp)
    for k in range(N):
        qm, vm, a = (Q[:, k] + Q[:, k+1])/2, (V[:, k] + V[:, k+1])/2, (V[:, k+1] - V[:, k])/dt; op.subject_to(Q[:, k+1] == Q[:, k] + dt*vm); Fz = F[1, k]
        op.subject_to(Fz >= 0); op.subject_to(Fz <= 8*r.mass*G); op.subject_to(op.bounded(-.6*Fz, F[0, k], .6*Fz)); op.subject_to(-F[2, k] >= heel*.8*Fz + ah*F[0, k]); op.subject_to(-F[2, k] <= toe*.8*Fz + ah*F[0, k])
        op.subject_to(M(qm, vm) @ a + h(qm, vm) == ca.vertcat(ca.DM.zeros(3), U[:, k]) + Jf(qm, vm).T @ F[:, k]); limits(Q[:, k+1], V[:, k+1], U[:, k]); op.subject_to(foot(Q[:, k+1], 0) == ca.vertcat(xl, ah, turn)); cost += dt*ca.sumsqr(U[:, k]/S)
        if k: cost += 1e-2*ca.sumsqr((U[:, k] - U[:, k-1])/S)
    ce = com(Q[:, -1], 0); op.subject_to(op.bounded(xl + heel*.3, ce[0], xl + toe*.4)); op.subject_to(V[:, -1] == 0); op.subject_to(op.bounded(turn - .1, Q[2, -1], turn + .5)); op.minimize(cost)
    # first guess: crouch, turn while tucked, land in a crouch
    rng = np.random.default_rng(seed); j = lambda *a: np.array(a, float); cr = j(-1.4, 1.6, -.6, .5, -.5); ex = j(-.2, .3, -.2, -2.4, -.3); tk = j(-1.7, 1.6, -.4, -1., -1.); ld = j(-1.2, 1.5, -.5, -.8, -.8)
    def put(Q, qa, qb, za, zb, pa, pb, bump=0.):
        n = Q.shape[1]
        for k in range(n):
            u = k/(n-1); a = qa + (qb - qa)*u; op.set_initial(Q[:, k], np.r_[0, (za + (zb - za)*u + 4*bump*u*(1-u)), pa + (pb - pa)*u, a + rng.normal(0, .02, 5)])
    put(Q1, cr, ex, .55*s, .80*s, .4, -.3); put(Q4, ex, ex, .80*s, .88*s, -.3, -.5); op.set_initial(T4, .12*ts); mid = N2//2
    for k in range(N2+1):
        u = k/N2; a = ex + (tk - ex)*min(1, 3*u) if u < .7 else tk + (ld - tk)*(u - .7)/.3; op.set_initial(Q2[:, k], np.r_[-.1*s*u, (.9 + .9*u*(1-u))*s*(1 - .2*u), -.5 + (turn + .9)*u, a])
        op.set_initial(V2[:, k], np.r_[0, (2.6 - 9.8*.5*u)*ts, (turn + .9)/(.5*ts), np.zeros(5)])
    put(Q, ld, j(-.8, 1.1, -.4, 0, -.4), .55*s, .7*s, turn + .4, turn + .1); op.set_initial(T1, .6*ts); op.set_initial(T2, .55*ts); op.set_initial(T3, .6*ts)
    for F_ in (F,): op.set_initial(F_[1, :], r.mass*G*1.5)
    if start:
        for a, b in zip((Q1, Q4, Q2, Q), start["q"]): op.set_initial(a, np.array(b).T)
        for a, b in zip((V1, V4, V2, V), start["v"]): op.set_initial(a, np.array(b).T)
        for a, b in zip((T1, T4, T2, T3), start["T"]): op.set_initial(a, b)
        op.set_initial(xl, start["xl"])
    op.solver("ipopt", dict(expand=True, print_time=False), dict(max_iter=2500, tol=1e-4, acceptable_tol=1e-3, acceptable_iter=8, constr_viol_tol=1e-4, print_level=5 if verbose else 0, print_frequency_iter=50, mu_strategy="adaptive"))
    try: op.solve(); good = True; val = op.value
    except RuntimeError:
        good = False; val = op.debug.value
        if verbose: op.debug.show_infeasibilities(4e-3)
    return good, dict(T=[float(val(t)) for t in (T1, T4, T2, T3)], q=[val(x).T.tolist() for x in (Q1, Q4, Q2, Q)], v=[val(x).T.tolist() for x in (V1, V4, V2, V)], u=[(val(x) / (S/strength)[:, None]).T.tolist() for x in (U1, U4, U2, U)], cost=float(val(cost)), xl=float(val(xl)), hit=float(val(L[1]))/r.mass, viol=float(op.debug.stats()["iterations"]["inf_pr"][-1]) if not good else 0.)


if __name__ == "__main__":
    ok, p = plan(sys.argv[1], verbose=True, strength=float(sys.argv[3]) if len(sys.argv) > 3 else .85, start=json.load(open(sys.argv[4])) if len(sys.argv) > 4 else None); print("solved" if ok else "NOT solved", p["T"], "impact speed", p["hit"], "viol", p["viol"]); open(sys.argv[2], "w").write(json.dumps(p))
