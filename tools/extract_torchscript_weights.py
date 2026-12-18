"""Extract float32 tensors from a TorchScript archive without torch. Writes name -> {shape, data} JSON."""
import json, pickle, struct, sys, zipfile, collections

src, dst = sys.argv[1], sys.argv[2]
z = zipfile.ZipFile(src)
root = z.namelist()[0].split('/')[0]

class Storage:
    def __init__(self, key, dtype): self.key, self.dtype = key, dtype

def rebuild_tensor(storage, offset, size, stride, *rest):
    return {"storage": storage, "offset": offset, "size": list(size), "stride": list(stride)}

class Obj:
    def __init__(self, *a, **k): self.d = {"_args": list(a)}
    def __setstate__(self, state):
        if not hasattr(self, "d"): self.d = {}
        self.d.update(state if isinstance(state, dict) else {"_state": state})

class U(pickle.Unpickler):
    def find_class(self, mod, name):
        if name in ("_rebuild_tensor_v2", "_rebuild_tensor"): return rebuild_tensor
        if mod == "collections" and name == "OrderedDict": return collections.OrderedDict
        if name.endswith("Storage"): return name
        return type(name, (Obj,), {})
    def persistent_load(self, pid):
        # ('storage', storage_type, key, location, numel)
        return Storage(pid[2], pid[1])

obj = U(z.open(f"{root}/data.pkl")).load()
out = {}
def walk(o, path):
    if isinstance(o, dict) and "storage" in o and isinstance(o.get("storage"), Storage):
        st = o["storage"]; raw = z.read(f"{root}/data/{st.key}")
        n = 1
        for s in o["size"]: n *= s
        vals = struct.unpack_from(f"<{n}f", raw, o["offset"] * 4)
        out[path] = {"shape": o["size"], "data": [float(v) for v in vals]}
        return
    if isinstance(o, Obj):
        walk(o.d, path); return
    if isinstance(o, dict):
        for k, v in o.items():
            if k == "_args": continue
            walk(v, f"{path}.{k}" if path else str(k))
    elif isinstance(o, (list, tuple)):
        for i, v in enumerate(o): walk(v, f"{path}[{i}]")
walk(obj, "")
for k, v in out.items(): print(k, v["shape"])
json.dump(out, open(dst, "w"))
