# Mechanical design

SolidWorks parts and assemblies of Lupoh. Keep all the files in the same folder so that the assemblies find their parts.

| File | Contents |
|---|---|
| `LPLupohComp2.SLDASM`, `LPLupohComp.SLDASM` | Complete robot |
| `LPEnsCuerpo.SLDASM` | Torso |
| `LPEnsHombroDer.SLDASM`, `LPEnsHombroIz.SLDASM` | Right and left hip modules |
| `LPEnsPiernaDerConfigurable.SLDASM`, `LPEnsPiernaIzConfigurable.SLDASM` | Right and left legs with adjustable segments |
| `LPEnsPataRodillaConfigurable.SLDASM`, `LPEnsPataTibConfigurable.SLDASM` | Adjustable leg subassemblies |

Main dimensions: hip separation 348 mm (longitudinal) and 176 mm (lateral), lateral offset between the abduction axis and the leg plane 82.4 mm.

The meshes used by the simulation are in `catkin_ws/src/lupoh_comp_conf2`. The actuator model (`LPak10-9v1-1`) belongs to its manufacturer and is included for reference only. See [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md).
