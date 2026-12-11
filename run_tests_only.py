from demo_infinitegraph import Navigator, Qualifier, Vertex

def build_base():
    A = {k: Vertex(k) for k in ("SGN", "DAD", "CXR", "HPH", "VII", "HAN")}
    for u, v, c in (("SGN","DAD",800), ("SGN","CXR",600), ("SGN","HAN",2500),
                    ("DAD","HAN",900), ("DAD","VII",400), ("CXR","VII",350),
                    ("CXR","HPH",500), ("VII","HAN",700), ("HPH","HAN",550), ("HPH","VII",200)):
        A[u].add_edge(A[v], c)
    return A

def names(p):
    return [v.name for v in p] if p else None

def check(code, cond, detail):
    print(f"{code}: {'PASS' if cond else 'FAIL'} | {detail}")

# TC01
A = build_base()
nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC01", names(b[0]) == ["SGN","HAN"] and b[1:] == (1, 2500, 4)
      and names(d[0]) == ["SGN","CXR","VII","HAN"] and d[1:] == (3, 1650, 6),
      f"BFS={names(b[0])} {b[1:]} | Dijkstra={names(d[0])} {d[1:]}")

# TC02
A = build_base()
nav = Navigator(A["SGN"], A["HAN"], lambda v: v.name not in ("VII", "HPH"))
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC02", names(b[0]) == ["SGN","HAN"] and b[1:] == (1, 2500, 4)
      and names(d[0]) == ["SGN","DAD","HAN"] and d[1:] == (2, 1700, 4),
      f"BFS={names(b[0])} {b[1:]} | Dijkstra={names(d[0])} {d[1:]}")

# TC03
A = build_base()
A["VII"].add_edge(A["SGN"], 500)
nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC03", names(b[0]) == ["SGN","HAN"] and b[1:] == (1, 2500, 4)
      and names(d[0]) == ["SGN","CXR","VII","HAN"] and d[1:] == (3, 1650, 6),
      f"Có chu trình VII->SGN | Dijkstra={names(d[0])} {d[1:]}")

# TC04
A = build_base()
A["DAD"].add_edge(A["HAN"], 750)
nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC04", names(b[0]) == ["SGN","HAN"] and b[1:] == (1, 2500, 4)
      and names(d[0]) == ["SGN","DAD","HAN"] and d[1:] == (2, 1550, 6),
      f"Đa cạnh DAD->HAN (750) | Dijkstra={names(d[0])} {d[1:]}")

# TC05
A = build_base()
A["PQC"] = Vertex("PQC")
nav = Navigator(A["SGN"], A["PQC"], Qualifier.ANY)
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC05", b == (None, 0, 0, 6) and d == (None, 0, 0, 6),
      f"Unreachable SGN->PQC | BFS={b} | Dijkstra={d}")

# TC06
A = build_base()
nav = Navigator(A["SGN"], A["SGN"], Qualifier.ANY)
b, d = nav.bfs_min_hops(), nav.dijkstra_min_cost()
check("TC06", names(b[0]) == ["SGN"] and b[1:] == (0, 0, 1)
      and names(d[0]) == ["SGN"] and d[1:] == (0, 0, 1),
      f"SGN->SGN | BFS={names(b[0])} {b[1:]} | Dijkstra={names(d[0])} {d[1:]}")