"""STL 메쉬를 격자 꼭짓점 묶기(vertex clustering)로 가볍게 만든다. 외부 라이브러리 없이 돈다.

사용법: python3 tools/decimate_stl.py <입력 폴더> <출력 폴더> <격자 크기(m)> 파일이름...
마인크래프트에서 매 프레임 그리기 때문에 Unitree 원본(수십만 삼각형)을 몇만 개로 줄인다.
"""
import os, struct, sys

def read_stl(path):
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 80)[0]
    if 84 + 50 * n == len(data):
        tris = []
        for i in range(n):
            v = struct.unpack_from("<12f", data, 84 + 50 * i)
            tris.append((v[3:6], v[6:9], v[9:12]))
        return tris
    # ASCII STL
    verts = [tuple(map(float, l.split()[1:4])) for l in data.decode("ascii", "ignore").splitlines() if l.strip().startswith("vertex")]
    return [tuple(verts[i:i + 3]) for i in range(0, len(verts), 3)]

def decimate(tris, cell):
    sums, keys = {}, []
    for t in tris:
        k3 = []
        for v in t:
            k = (round(v[0] / cell), round(v[1] / cell), round(v[2] / cell))
            s = sums.setdefault(k, [0.0, 0.0, 0.0, 0])
            s[0] += v[0]; s[1] += v[1]; s[2] += v[2]; s[3] += 1
            k3.append(k)
        keys.append(tuple(k3))
    rep = {k: (s[0] / s[3], s[1] / s[3], s[2] / s[3]) for k, s in sums.items()}
    seen, out = set(), []
    for a, b, c in keys:
        if a == b or b == c or a == c:
            continue
        sig = tuple(sorted((a, b, c)))
        if sig in seen:
            continue
        seen.add(sig)
        out.append((rep[a], rep[b], rep[c]))
    return out

def write_stl(path, tris):
    with open(path, "wb") as f:
        f.write(b"decimated for g1balance".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        for a, b, c in tris:
            u = [b[i] - a[i] for i in range(3)]; w = [c[i] - a[i] for i in range(3)]
            n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
            l = sum(x * x for x in n) ** 0.5 or 1.0
            f.write(struct.pack("<12fH", *(x / l for x in n), *a, *b, *c, 0))

if __name__ == "__main__":
    src, dst, cell = sys.argv[1], sys.argv[2], float(sys.argv[3])
    os.makedirs(dst, exist_ok=True)
    total_in = total_out = 0
    for name in sys.argv[4:]:
        tris = read_stl(os.path.join(src, name))
        out = decimate(tris, cell)
        write_stl(os.path.join(dst, name.lower()), out)
        total_in += len(tris); total_out += len(out)
        print(f"{name}: {len(tris)} -> {len(out)}")
    print(f"total {total_in} -> {total_out}")
