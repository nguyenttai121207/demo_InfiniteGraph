# demo_infinitegraph.py — mô phỏng nguyên lý InfiniteGraph (Objectivity), kịch bản FlightPlan
from collections import deque
import heapq

class Edge:
    def __init__(self, dest, cost):
        self.dest, self.cost = dest, cost  # dest: Vertex; cost đọc trực tiếp trên đối tượng

class Vertex:
    def __init__(self, name):
        self.name, self.edges = name, []  # lần theo danh sách Edge kề, không tra bảng/chỉ mục
    def add_edge(self, dest, cost):
        self.edges.append(Edge(dest, cost))

class Qualifier:  # mượn tên API InfiniteGraph
    ANY = lambda v: True

class Guide:
    SIMPLE_BREADTH_FIRST = "SIMPLE_BREADTH_FIRST"

class Navigator:
    def __init__(self, start, goal, qualifier=Qualifier.ANY):
        self.start, self.goal, self.qualifier = start, goal, qualifier

    def _ok(self, v):
        return self.qualifier(v)

    def bfs_min_hops(self):  # ít chặng dừng nhất — Guide.SIMPLE_BREADTH_FIRST
        q, seen, vis = deque([(self.start, [self.start], 0)]), {self.start.name}, 0
        while q:
            u, path, cost = q.popleft(); vis += 1
            if u is self.goal:
                return path, len(path) - 1, cost, vis
            for e in u.edges:  # hop: đi theo liên kết đối tượng
                if e.dest.name not in seen and self._ok(e.dest):
                    seen.add(e.dest.name)
                    q.append((e.dest, path + [e.dest], cost + e.cost))
        return None, 0, 0, vis

    def dijkstra_min_cost(self):  # tổng cost thấp nhất, đọc Edge.cost
        pq, dist, prev, vis = [(0, id(self.start), self.start)], {self.start.name: 0}, {}, 0
        while pq:
            c, _, u = heapq.heappop(pq)
            if c > dist.get(u.name, 1e18):
                continue
            vis += 1
            if u is self.goal:
                path = [u]
                while u.name in prev:
                    u = prev[u.name]; path.append(u)
                path.reverse()
                return path, len(path) - 1, c, vis
            for e in u.edges:
                if not self._ok(e.dest):
                    continue
                nc = c + e.cost
                if nc < dist.get(e.dest.name, 1e18):
                    dist[e.dest.name] = nc
                    prev[e.dest.name] = u
                    heapq.heappush(pq, (nc, id(e.dest), e.dest))
        return None, 0, 0, vis

def bao_cao(ten, path, hops, cost, vis):
    lo = " -> ".join(v.name for v in path) if path else "(không có)"
    print(f"\n=== {ten} ===\nLộ trình: {lo}\nHops: {hops} | Tổng chi phí: {cost} | Đỉnh đã duyệt: {vis}")

if __name__ == "__main__":
    A = {k: Vertex(k) for k in ("SGN", "DAD", "CXR", "HPH", "VII", "HAN")}
    # đồ thị có hướng ~10 chuyến bay nội địa (giá vé = cost)
    for u, v, c in (("SGN","DAD",800),("SGN","CXR",600),("SGN","HAN",2500),
                    ("DAD","HAN",900),("DAD","VII",400),("CXR","VII",350),
                    ("CXR","HPH",500),("VII","HAN",700),("HPH","HAN",550),("HPH","VII",200)):
        A[u].add_edge(A[v], c)
    print("FlightPlan SGN -> HAN | Guide.SIMPLE_BREADTH_FIRST + Dijkstra trên đồ thị hướng đối tượng")
    print("Chuyến: SGN-DAD 800, SGN-CXR 600, SGN-HAN 2500, DAD-HAN 900, DAD-VII 400,")
    print("        CXR-VII 350, CXR-HPH 500, VII-HAN 700, HPH-HAN 550, HPH-VII 200")
    nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
    bao_cao("BFS (SIMPLE_BREADTH_FIRST) — ít hops nhất", *nav.bfs_min_hops())
    bao_cao("Dijkstra — tổng cost thấp nhất", *nav.dijkstra_min_cost())
