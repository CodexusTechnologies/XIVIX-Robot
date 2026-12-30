// Negotiated-congestion (PathFinder) router for the Brain board. 0.1 mm grid, signal layers F, In2, B, planes on In1/In3/In4.
// Input and output are plain text, see route() in build_pcb.py.   g++ -O2 -std=c++17 router.cpp -o router
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <vector>
using namespace std;
static const double G = .1; static int W, H; static const int L = 3; static double CLR = .15; static const float ZW = getenv("ZW") ? atof(getenv("ZW")) : 20;
static const double HW[3] = {.075, .125, .225};                       // half widths: signal, power, via
struct Rect { double x0, y0, x1, y1; int net, mask; bool smd; };       // mask bit per signal layer
struct Zone { int net, layer; vector<pair<double,double>> p; };         // layer 0..2 signal, 3 = plane
struct Hole { double x, y, r; };
static vector<Rect> rects; static vector<Zone> zones; static vector<Hole> holes; static vector<string> names; static vector<int> cls;
static vector<int> hard[3]; static vector<short> pres[3]; static vector<float> hist_; static vector<char> smd, soft; static vector<short> hole;
static inline int id(int l, int x, int y) { return (l*H + y)*W + x; }
static bool inside(const Zone &z, double x, double y) { bool c = false; size_t n = z.p.size(); for (size_t i = 0, j = n-1; i < n; j = i++) { auto a = z.p[i], b = z.p[j]; if ((a.second > y) != (b.second > y) && x < (b.first-a.first)*(y-a.second)/(b.second-a.second)+a.first) c = !c; } return c; }
template <class F> static void around(double x0, double y0, double x1, double y1, double r, F f) {
  int a = max(0, (int)floor((x0-r)/G)), b = min(W-1, (int)ceil((x1+r)/G)), c = max(0, (int)floor((y0-r)/G)), d = min(H-1, (int)ceil((y1+r)/G));
  for (int y = c; y <= d; y++) for (int x = a; x <= b; x++) { double px = x*G, py = y*G, dx = max({x0-px, 0., px-x1}), dy = max({y0-py, 0., py-y1}); if (dx*dx + dy*dy < r*r - 1e-9) f(x, y); } }
struct Path { vector<int> cells; };                                     // node ids; layer 3 = plane
struct Net { vector<vector<int>> comps; vector<Path> paths; vector<char> plane; bool hasPlane = false; };
static vector<Net> nets;
static void mark(const Path &p, int c, int s) {
  // every distinct cell of the track, once per layer; vias on all layers
  auto put = [&](int l, int x, int y, double hw) { for (int k = 0; k < 3; k++) { double r = hw + CLR + HW[k]; around(x*G, y*G, x*G, y*G, r, [&](int a, int b) { pres[k][id(l, a, b)] += s; }); } };
  for (size_t i = 0; i < p.cells.size(); i++) { int n = p.cells[i], l = n/(W*H), y = n/W % H, x = n % W; if (l < 3) put(l, x, y, HW[c]);
    if (i) { int m = p.cells[i-1]; if (m/(W*H) != l) { for (int q = 0; q < 3; q++) put(q, x, y, HW[2]); around(x*G, y*G, x*G, y*G, .2 + .25, [&](int a, int b) { hole[b*W + a] += s; }); } } } }
int main() {
  double bw, bh; int nn, nr, nz, nh; cin >> bw >> bh >> nn; W = (int)round(bw/G)+1; H = (int)round(bh/G)+1; names.resize(nn); cls.resize(nn); for (int i = 0; i < nn; i++) cin >> names[i] >> cls[i];
  cin >> nr; rects.resize(nr); for (auto &r : rects) cin >> r.x0 >> r.y0 >> r.x1 >> r.y1 >> r.net >> r.mask >> r.smd;
  cin >> nz; zones.resize(nz); for (auto &z : zones) { int k; cin >> z.net >> z.layer >> k; z.p.resize(k); for (auto &q : z.p) cin >> q.first >> q.second; }
  cin >> nh; holes.resize(nh); for (auto &h : holes) cin >> h.x >> h.y >> h.r;
  int N = L*W*H; for (int k = 0; k < 3; k++) { hard[k].assign(N, -1); pres[k].assign(N, 0); } hist_.assign(N, 0); smd.assign(W*H, 0); soft.assign(N, 0); hole.assign(W*H, 0); nets.resize(nn);
  auto own = [&](int k, int i, int net) { int &h = hard[k][i]; h = h == -1 ? net : h == net ? net : -2; };
  for (auto &r : rects) { for (int l = 0; l < 3; l++) if (r.mask >> l & 1) for (int k = 0; k < 3; k++) around(r.x0, r.y0, r.x1, r.y1, CLR + HW[k], [&](int x, int y) { own(k, id(l, x, y), r.net); }); if (r.smd) around(r.x0, r.y0, r.x1, r.y1, .12, [&](int x, int y) { smd[y*W+x] = 1; }); }
  for (auto &h : holes) around(h.x, h.y, h.x, h.y, h.r + .1 + .25, [&](int x, int y) { hole[y*W+x] += 1000; });
  for (int l = 0; l < 3; l++) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) for (int k = 0; k < 3; k++) { double e = .27 + HW[k]; if (x*G < e || y*G < e || x*G > bw-e || y*G > bh-e) hard[k][id(l, x, y)] = -2; }
  vector<int> znet(N, -1); for (auto &z : zones) if (z.layer < 3) for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (inside(z, x*G, y*G)) { soft[id(z.layer, x, y)] = 1; znet[id(z.layer, x, y)] = z.net; }
  // components: pads, merged through zones and planes
  for (int n = 0; n < nn; n++) { Net &T = nets[n]; T.plane.assign(0, 0); for (auto &z : zones) if (z.net == n && z.layer == 3) { T.hasPlane = true; if (T.plane.empty()) T.plane.assign(W*H, 0); for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) if (inside(z, x*G, y*G)) T.plane[y*W+x] = 1; } }
  for (int n = 0; n < nn; n++) { Net &T = nets[n]; vector<vector<int>> c; vector<vector<int>> zc;
    for (auto &r : rects) if (r.net == n) { vector<int> v; for (int l = 0; l < 3; l++) if (r.mask >> l & 1) { double q = min(r.x1-r.x0, r.y1-r.y0) * .2; around(r.x0+q, r.y0+q, r.x1-q, r.y1-q, 1e-4, [&](int x, int y) { v.push_back(id(l, x, y)); }); }   /* stay clear of rounded corners */ if (r.mask == 7 && T.hasPlane) { int x = (int)round((r.x0+r.x1)/2/G), y = (int)round((r.y0+r.y1)/2/G); if (T.plane[y*W+x]) v.push_back(id(3, x, y)); } if (!v.empty()) c.push_back(v); else fprintf(stderr, "pad without grid cell on %s\n", names[n].c_str()); }
    for (auto &z : zones) if (z.net == n && z.layer < 3) { vector<int> v; for (int y = 0; y < H; y++) for (int x = 0; x < W; x++) { int i = id(z.layer, x, y); if (znet[i] == n && inside(z, x*G+.3, y*G) && inside(z, x*G-.3, y*G) && inside(z, x*G, y*G+.3) && inside(z, x*G, y*G-.3) && (hard[1][i] == -1 || hard[1][i] == n)) v.push_back(i); } c.push_back(v); }
    vector<int> par(c.size()); for (size_t i = 0; i < par.size(); i++) par[i] = i; auto find = [&](int a) { while (par[a] != a) a = par[a] = par[par[a]]; return a; }; map<int,int> at; int pl = -1;
    for (size_t i = 0; i < c.size(); i++) for (int q : c[i]) { if (q >= N) { if (pl < 0) pl = i; else par[find(i)] = find(pl); } auto it = at.find(q); if (it == at.end()) at[q] = i; else par[find(i)] = find(it->second); }
    map<int, vector<int>> g; for (size_t i = 0; i < c.size(); i++) { auto &v = g[find(i)]; v.insert(v.end(), c[i].begin(), c[i].end()); } if (T.hasPlane && pl < 0) g[-1] = {id(3, 0, 0)};
    for (auto &k : g) T.comps.push_back(k.second); }
  vector<float> dist(4*W*H, 1e30f); vector<int> from(4*W*H, -1); vector<int> touched; double pf = .5; vector<int> fail(nn, 0);
  auto route = [&](int n) { Net &T = nets[n]; int c = cls[n]; bool allok = true; vector<vector<int>> comp = T.comps; T.paths.clear(); vector<pair<int,int>> ownv; vector<int> tag(4*W*H, -1); for (size_t i = 0; i < comp.size(); i++) for (int q : comp[i]) tag[q] = i;
    int planeComp = -1; if (T.hasPlane) for (size_t i = 0; i < comp.size(); i++) for (int q : comp[i]) if (q >= N) { planeComp = i; }
    vector<char> done(comp.size(), 0); size_t cur = 0; size_t best = 0; for (size_t i = 0; i < comp.size(); i++) if ((int)i == planeComp) { cur = i; best = 1; } else if (!best && comp[i].size() > comp[cur].size()) cur = i;
    done[cur] = 1; bool planeIn = (int)cur == planeComp; vector<int> tree = planeIn ? vector<int>() : comp[cur]; if (planeIn) for (int q : comp[cur]) if (q < N) tree.push_back(q); size_t left = comp.size() - 1;
    for (size_t want = 0; left; ) { // grow from an unconnected component toward the tree, so plane nets stay local
      while (want < comp.size() && done[want]) want++; if (want >= comp.size()) break;
      for (int q : tree) tag[q] = -7;
      typedef pair<float,int> P; priority_queue<P, vector<P>, greater<P>> Q; touched.clear(); for (int q : comp[want]) if (q < N) { dist[q] = 0; from[q] = -1; touched.push_back(q); Q.push({0, q}); }
      int goal = -1;
      while (!Q.empty()) { auto [d, u] = Q.top(); Q.pop(); if (d > dist[u]) continue; if (u >= N || tag[u] == -7) { goal = u; break; }
        int l = u/(W*H), y = u/W % H, x = u % W;
        for (int k = 0; k < 8; k++) { static const int DX[] = {1,-1,0,0,1,1,-1,-1}, DY[] = {0,0,1,-1,1,-1,1,-1}; int a = x+DX[k], b = y+DY[k]; if (a < 0 || b < 0 || a >= W || b >= H) continue; int v = id(l, a, b); int h = hard[c][v]; if (h != -1 && h != n) continue;
          float w = (k < 4 ? 1.f : 1.4142f) * (1 + hist_[v]) * (1 + pf*pres[c][v]); if (soft[v] && znet[v] != n) w *= ZW; if (dist[v] > d + w) { if (dist[v] > 1e29f) touched.push_back(v); dist[v] = d + w; from[v] = u; Q.push({d + w, v}); } }
        int s = y*W + x; bool ok = !smd[s] && hole[s] < 1000; for (auto &o : ownv) { int ax = abs(o.first - x), ay = abs(o.second - y); if ((ax || ay) && ax*ax + ay*ay < 21) ok = false; } for (int q = 0; ok && q < 3; q++) { int h = hard[2][id(q, x, y)]; if (h != -1 && h != n) ok = false; }
        if (ok) { float pv = 0; for (int q = 0; q < 3; q++) pv += pres[2][id(q, x, y)] + ((soft[id(q, x, y)] && znet[id(q, x, y)] != n) ? 6.f : 0.f); float w = 9 * (1 + hist_[id(0, x, y)]) + 9*pf*(pv + 2*hole[s]); for (int q = 0; q < 3; q++) if (q != l) { int v = id(q, x, y); if (dist[v] > d + w) { if (dist[v] > 1e29f) touched.push_back(v); dist[v] = d + w; from[v] = u; Q.push({d + w, v}); } }
          if (planeIn && T.plane[s]) { int v = id(3, x, y); if (dist[v] > d + w*.7f) { if (dist[v] > 1e29f) touched.push_back(v); dist[v] = d + w*.7f; from[v] = u; Q.push({d + w*.7f, v}); } } } }
      if (goal < 0) { allok = false; if (getenv("DBG")) { int q = comp[want][0]; fprintf(stderr, "  stuck %s at %.1f %.1f layer %d\n", names[n].c_str(), (q % W)*G, (q/W % H)*G, q/(W*H)); } done[want] = 1; left--; for (int q : touched) dist[q] = 1e30f; continue; }
      Path p; for (int q = goal; q >= 0; q = from[q]) p.cells.push_back(q); for (int q : touched) dist[q] = 1e30f; mark(p, c, 1); for (size_t i = 1; i < p.cells.size(); i++) if (p.cells[i]/(W*H) != p.cells[i-1]/(W*H)) { int q = p.cells[i]; ownv.push_back({q % W, q/W % H}); } T.paths.push_back(p); for (int q : p.cells) if (q < N) tree.push_back(q); tree.insert(tree.end(), comp[want].begin(), comp[want].end()); if ((int)want == planeComp) planeIn = true; done[want] = 1; left--; }
    return allok; };
  vector<int> order; for (int n = 0; n < nn; n++) if (nets[n].comps.size() > 1) order.push_back(n); sort(order.begin(), order.end(), [&](int a, int b) { return nets[a].comps.size() < nets[b].comps.size(); });
  { mt19937 g(getenv("SEED") ? atoi(getenv("SEED")) : 1); if (getenv("SEED")) stable_sort(order.begin(), order.end(), [&](int a, int b) { return nets[a].comps.size()/3 < nets[b].comps.size()/3; }); if (getenv("SEED")) for (size_t i = 0; i + 4 < order.size(); i += 4) shuffle(order.begin()+i, order.begin()+i+4, g); }
  set<int> todo(order.begin(), order.end()); int bestbad = 1 << 30; vector<vector<Path>> bestp(nn); vector<int> bestfail;
  for (int it = 0; it < 160 && !todo.empty(); it++) {
    for (int n : order) if (todo.count(n)) { for (auto &p : nets[n].paths) mark(p, cls[n], -1); fail[n] = !route(n); }
    // conflicts: a track cell that lies inside another net's clearance
    set<int> bad; int cnt = 0; for (int n : order) { for (auto &p : nets[n].paths) mark(p, cls[n], -1); for (auto &p : nets[n].paths) for (size_t i = 0; i < p.cells.size(); i++) { int q = p.cells[i]; if (q < N && pres[cls[n]][q] > 0) { bad.insert(n); cnt++; hist_[q] += .4f; }
          if (i && p.cells[i-1]/(W*H) != q/(W*H)) { int s = q % (W*H); for (int l = 0; l < 3; l++) if (pres[2][s + l*W*H] > 0) { bad.insert(n); cnt++; hist_[s + l*W*H] += .4f; } if (hole[s] % 1000 > 0) { bad.insert(n); cnt++; hist_[s] += .4f; } } } for (auto &p : nets[n].paths) mark(p, cls[n], 1); }
    int nf = 0; for (int n : order) nf += fail[n]; if (cnt + 100000*nf < bestbad) { bestbad = cnt + 100000*nf; for (int n : order) bestp[n] = nets[n].paths; bestfail = fail; }
    fprintf(stderr, "pass %d conflicts %d nets %zu unreachable %d\n", it+1, cnt, bad.size(), nf); if (it > 100 && it % 10 == 9) for (int n : bad) for (auto &p : nets[n].paths) for (int q : p.cells) if (q < N) { mark(p, cls[n], 0); if (hist_[q] > 6) { fprintf(stderr, "  %s %.1f %.1f l%d\n", names[n].c_str(), (q % W)*G, (q/W % H)*G, q/(W*H)); break; } } todo = bad; if (it > 30 && it % 5 == 0) { set<int> near; for (int n : bad) for (auto &p : nets[n].paths) for (int q : p.cells) if (q < N && hist_[q] > 2) around((q % W)*G, (q/W % H)*G, (q % W)*G, (q/W % H)*G, 1.2, [&](int x, int y) { near.insert(x + y*W); }); for (int n : order) { bool hitn = false; for (auto &p : nets[n].paths) for (int q : p.cells) if (q < N && near.count(q % (W*H))) hitn = true; if (hitn) todo.insert(n); } } if (it > 4 && it % 15 == 0 && !bad.empty()) for (int n : order) todo.insert(n); pf = min(pf*1.2, 40.); if (it % 40 == 39) { pf = 2; for (auto &h : hist_) h *= .5f; mt19937 g(it); shuffle(order.begin(), order.end(), g); } if (bad.empty()) break; }
  for (int n : order) { if (bestfail[n]) fprintf(stderr, "UNREACHABLE %s\n", names[n].c_str());
    for (auto &p : bestp[n]) { size_t i = 0; while (i + 1 < p.cells.size()) { int a = p.cells[i], b = p.cells[i+1], la = a/(W*H), lb = b/(W*H); if (la != lb) { printf("V %s %.2f %.2f\n", names[n].c_str(), (a % W)*G, (a/W % H)*G); i++; continue; }
        int dx = b % W - a % W, dy = b/W % H - a/W % H; size_t j = i+1; while (j+1 < p.cells.size() && p.cells[j+1]/(W*H) == la && p.cells[j+1] % W - p.cells[j] % W == dx && p.cells[j+1]/W % H - p.cells[j]/W % H == dy) j++;
        int e = p.cells[j]; printf("T %s %d %.3f %.2f %.2f %.2f %.2f\n", names[n].c_str(), la, HW[cls[n]]*2, (a % W)*G, (a/W % H)*G, (e % W)*G, (e/W % H)*G); i = j; } } }
  return bestbad > 0; }
