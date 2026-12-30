import json, itertools
free = {  # block, reg, vendor value, free-bit mask
 (0x62,0):(0xa8,0x9f), (0x62,2):(0x87,0x60), (0x62,3):(0x7f,0xdf), (0x62,4):(0x3f,0xff), (0x62,8):(0x00,0xff),
 (0x62,9):(0x02,0xff), (0x62,10):(0xf0,0xff), (0x62,11):(0x48,0xbf),
 (0x63,0):(0x17,0xe5), (0x63,1):(0xf3,0xfc), (0x63,2):(0x00,0xfe)}
plan = []
for (b, r), (v, m) in free.items():
    bits = [i for i in range(8) if m >> i & 1]
    for combo in range(1 << len(bits)):
        x = v & ~m
        for j, bi in enumerate(bits):
            if combo >> j & 1: x |= 1 << bi
        if x == v: continue
        plan.append([f"{b:02x}{r:02x}{x:02x}", 0])
json.dump(plan, open("planA.json", "w")); print(len(plan))
json.dump(free and {f"{b:02x}{r:02x}": [v, m] for (b, r), (v, m) in free.items()}, open("free.json", "w"))
