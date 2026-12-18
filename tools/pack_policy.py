"""JSON(이름 -> shape, data)으로 뽑은 정책 가중치를 Java가 읽는 이진 파일로 묶는다.

형식(빅엔디언): b"G1PW", int32 개수, 각 텐서마다 UTF 이름, int32 차원 수, int32 크기들, float32 값들.
사용법: python3 tools/pack_policy.py g1_policy.json core/src/main/resources/g1/policy.bin
"""
import json, struct, sys

src, dst = sys.argv[1], sys.argv[2]
tensors = json.load(open(src))
with open(dst, "wb") as f:
    f.write(b"G1PW")
    f.write(struct.pack(">i", len(tensors)))
    for name, t in tensors.items():
        raw = name.encode("utf-8")
        f.write(struct.pack(">H", len(raw)) + raw)
        f.write(struct.pack(">i", len(t["shape"])))
        for s in t["shape"]:
            f.write(struct.pack(">i", s))
        f.write(struct.pack(f">{len(t['data'])}f", *t["data"]))
print("wrote", dst, len(tensors), "tensors")
