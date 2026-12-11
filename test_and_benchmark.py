# test_and_benchmark.py — Đặt cùng thư mục với demo_infinitegraph.py
import csv
import os
import platform
import random
import statistics
import sys
import time

from demo_infinitegraph import Navigator, Qualifier, Vertex

SEED = 42


def build_base_flightplan():
    A = {k: Vertex(k) for k in ("SGN", "DAD", "CXR", "HPH", "VII", "HAN")}
    edges = (
        ("SGN", "DAD", 800), ("SGN", "CXR", 600), ("SGN", "HAN", 2500),
        ("DAD", "HAN", 900), ("DAD", "VII", 400), ("CXR", "VII", 350),
        ("CXR", "HPH", 500), ("VII", "HAN", 700), ("HPH", "HAN", 550),
        ("HPH", "VII", 200),
    )
    for u, v, c in edges:
        A[u].add_edge(A[v], c)
    return A


def names(path):
    return [v.name for v in path] if path else None


def run_test_cases():
    results = []

    # TC01: Kịch bản chuẩn FlightPlan
    A = build_base_flightplan()
    nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok1 = (
        names(p_b) == ["SGN", "HAN"] and (h_b, c_b, v_b) == (1, 2500, 4)
        and names(p_d) == ["SGN", "CXR", "VII", "HAN"] and (h_d, c_d, v_d) == (3, 1650, 6)
    )
    results.append(("TC01", "PASS" if ok1 else "FAIL",
                    f"BFS={names(p_b)} ({h_b} hop, {c_b}, vis={v_b}) | Dijkstra={names(p_d)} ({h_d} hops, {c_d}, vis={v_d})"))

    # TC02: Qualifier chặn VII và HPH
    A = build_base_flightplan()
    q_avoid = lambda v: v.name not in ("VII", "HPH")
    nav = Navigator(A["SGN"], A["HAN"], q_avoid)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok2 = (
        names(p_b) == ["SGN", "HAN"] and (h_b, c_b, v_b) == (1, 2500, 4)
        and names(p_d) == ["SGN", "DAD", "HAN"] and (h_d, c_d, v_d) == (2, 1700, 4)
    )
    results.append(("TC02", "PASS" if ok2 else "FAIL",
                    f"BFS={names(p_b)} (vis={v_b}) | Dijkstra={names(p_d)} ({h_d} hops, {c_d}, vis={v_d})"))

    # TC03: Chu trình có hướng VII -> SGN (500)
    A = build_base_flightplan()
    A["VII"].add_edge(A["SGN"], 500)
    nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok3 = (
        names(p_b) == ["SGN", "HAN"] and c_b == 2500
        and names(p_d) == ["SGN", "CXR", "VII", "HAN"] and c_d == 1650
    )
    results.append(("TC03", "PASS" if ok3 else "FAIL",
                    f"Kết thúc hữu hạn có chu trình | Dijkstra={names(p_d)} ({c_d})"))

    # TC04: Đa cạnh song song DAD -> HAN (750)
    A = build_base_flightplan()
    A["DAD"].add_edge(A["HAN"], 750)
    nav = Navigator(A["SGN"], A["HAN"], Qualifier.ANY)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok4 = (
        names(p_b) == ["SGN", "HAN"] and c_b == 2500
        and names(p_d) == ["SGN", "DAD", "HAN"] and (h_d, c_d, v_d) == (2, 1550, 6)
    )
    results.append(("TC04", "PASS" if ok4 else "FAIL",
                    f"Dijkstra chọn đa cạnh mới: {names(p_d)} ({h_d} hops, {c_d}, vis={v_d})"))

    # TC05: Đỉnh đích cô lập PQC
    A = build_base_flightplan()
    A["PQC"] = Vertex("PQC")
    nav = Navigator(A["SGN"], A["PQC"], Qualifier.ANY)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok5 = (p_b is None and (h_b, c_b, v_b) == (0, 0, 6)
           and p_d is None and (h_d, c_d, v_d) == (0, 0, 6))
    results.append(("TC05", "PASS" if ok5 else "FAIL",
                    f"Unreachable SGN->PQC: BFS vis={v_b}, Dijkstra vis={v_d}, path=None"))

    # TC06: Nguồn trùng đích SGN -> SGN
    A = build_base_flightplan()
    nav = Navigator(A["SGN"], A["SGN"], Qualifier.ANY)
    p_b, h_b, c_b, v_b = nav.bfs_min_hops()
    p_d, h_d, c_d, v_d = nav.dijkstra_min_cost()
    ok6 = (names(p_b) == ["SGN"] and (h_b, c_b, v_b) == (0, 0, 1)
           and names(p_d) == ["SGN"] and (h_d, c_d, v_d) == (0, 0, 1))
    results.append(("TC06", "PASS" if ok6 else "FAIL",
                    f"Nguồn trùng đích: path=['SGN'], hops=0, cost=0, vis=1"))

    return results


def build_synthetic_vertices(n, avg_deg=6, seed=SEED):
    rng = random.Random(seed + n)
    verts = [Vertex(f"V{i:05d}") for i in range(n)]
    edge_count = 0
    # Chuỗi xương sống bảo đảm tính liên thông cơ bản
    for i in range(n - 1):
        verts[i].add_edge(verts[i + 1], rng.randint(100, 2500))
        edge_count += 1
    # Bổ sung cạnh ngẫu nhiên đạt bậc ra trung bình ~ avg_deg
    for i in range(n):
        extra = max(0, avg_deg - 1)
        for _ in range(extra):
            j = rng.randrange(n)
            if j != i:
                verts[i].add_edge(verts[j], rng.randint(100, 2500))
                edge_count += 1
    return verts, edge_count


def run_benchmark(scales=(100, 1000, 5000, 10000), num_queries=20, warmups=2, runs=10):
    rows = []
    for n in scales:
        verts, e_cnt = build_synthetic_vertices(n, avg_deg=6, seed=SEED)
        rng = random.Random(SEED + n * 7)
        pairs = [tuple(rng.sample(verts, 2)) for _ in range(num_queries)]

        for algo_name, method_name in (("BFS", "bfs_min_hops"), ("Dijkstra", "dijkstra_min_cost")):
            # Warm-up
            for _ in range(warmups):
                for s, t in pairs:
                    getattr(Navigator(s, t, Qualifier.ANY), method_name)()

            # Đo 10 lượt chính thức
            run_ms = []
            vis_list = []
            hop_list = []
            for r_idx in range(runs):
                t0 = time.perf_counter()
                for s, t in pairs:
                    p, h, _, vis = getattr(Navigator(s, t, Qualifier.ANY), method_name)()
                    if r_idx == 0:
                        vis_list.append(vis)
                        if p is not None:
                            hop_list.append(h)
                run_ms.append(((time.perf_counter() - t0) * 1000.0) / num_queries)

            rows.append({
                "scale": f"{n:,} đỉnh ({e_cnt:,} cạnh)".replace(",", "."),
                "algorithm": algo_name,
                "median_ms": round(statistics.median(run_ms), 3),
                "avg_vis": round(statistics.mean(vis_list), 1),
                "avg_hops": round(statistics.mean(hop_list), 2) if hop_list else 0.0,
            })
    return rows


def main():
    print("[1/2] Chạy 6 ca kiểm thử TC01 - TC06 trên mã nguồn demo_infinitegraph.py...")
    tc_results = run_test_cases()

    print("[2/2] Chạy đo mở rộng quy mô (100 / 1.000 / 5.000 / 10.000 đỉnh)...")
    bench_rows = run_benchmark()

    with open("results_benchmark.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=["scale", "algorithm", "median_ms", "avg_vis", "avg_hops"])
        w.writeheader()
        w.writerows(bench_rows)

    os_info = f"{platform.system()} {platform.release()} ({platform.machine()})"
    cpu_info = f"{platform.processor() or 'Không rõ tên CPU'} ({os.cpu_count()} luồng logic)"
    py_info = f"Python {sys.version.split()[0]}"

    lines = [
        "=== BẢNG 3: KẾT QUẢ KIỂM THỬ TC01 - TC06 ===",
        *[f"- {tid}: {st} | {det}" for tid, st, det in tc_results],
        "",
        "=== BẢNG 4: THÔNG SỐ MÔI TRƯỜNG ===",
        f"- Hệ điều hành và kiến trúc: {os_info}",
        f"- CPU: {cpu_info} (ghi bổ sung dung lượng RAM máy)",
        f"- Phiên bản Python: {py_info}",
        "",
        "=== BẢNG 6: KẾT QUẢ ĐO MỞ RỘNG QUY MÔ ===",
        "| Quy mô dữ liệu | Thuật toán | Thời gian trung vị (ms) | Số đỉnh đã duyệt trung bình (vis) | Số chặng trung bình (hops) |",
        "| :--- | :--- | :---: | :---: | :---: |",
        *[
            f"| {r['scale']} | {r['algorithm']} | {r['median_ms']} | {r['avg_vis']} | {r['avg_hops']} |"
            for r in bench_rows
        ],
    ]

    report_txt = "\n".join(lines)
    with open("bang_ket_qua_docs.txt", "w", encoding="utf-8") as f:
        f.write(report_txt)

    print("\n" + report_txt)
    print("\nĐã lưu kết quả vào results_benchmark.csv và bang_ket_qua_docs.txt")


if __name__ == "__main__":
    main()