import json, random
free = {k: tuple(v) for k, v in json.load(open("free.json")).items()}
bits = [(k, i) for k, (v, m) in free.items() for i in range(8) if m >> i & 1]
print(len(bits), "free bits")
def cfg_from(flips):
    regs = {}
    for k, i in flips:
        v, m = free[k]
        regs[k] = regs.get(k, v) ^ (1 << i)
    return ",".join(f"{k}{x:02x}" for k, x in sorted(regs.items()))
random.seed(29)
B = []
for n in range(700):
    flips = random.sample(bits, 6)
    B.append([cfg_from(flips), 0])
json.dump(B, open("planB.json", "w"))
# C: every single-bit flip and the all-free-bits-inverted value of each register, with recal (flags 1), twice
C = []
for rep in range(2):
    for b in bits: C.append([cfg_from([b]), 1])
    for k, (v, m) in free.items(): C.append([f"{k}{v ^ m:02x}", 1])
json.dump(C, open("planC.json", "w"))
print(len(B), len(C))
