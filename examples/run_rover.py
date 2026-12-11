import callform
from rover import rover, spiked_wheel

with callform.build(
    overrides={"rover[0]/wheel#left0": {"radius": 0.25}},
    replacements={"rover[0]/wheel#right2": spiked_wheel},
) as b:
    rover()
print(callform.find_candidates("wheel", 0.15))
print(b.candidates("rover[0]/wheel#right2"))
print(b.to_json(indent=2))
