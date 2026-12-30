# Third-party notices

This is a provenance record, not legal advice. The MIT licence of this repository covers repository-authored code
and documentation. It does not replace the terms of any dependency, model, dataset, simulator or asset.

## Data

| data | licence | attribution |
|---|---|---|
| [Uoma10, Ranta10, Natura 2000](https://www.syke.fi/en/environmental-data/use-license-and-responsibilities) | CC BY 4.0 | Finnish Environment Institute (Syke) |
| [Elevation model 2 m](https://www.maanmittauslaitos.fi/en/maps-and-spatial-data/datasets-and-interfaces/product-descriptions/elevation-model-2-m), 09/2026 and 10/2026 | CC BY 4.0 | National Land Survey of Finland (via CSC Paituli) |
| [Geographical names](https://www.maanmittauslaitos.fi/en/maps-and-spatial-data/datasets-and-interfaces/product-descriptions/geographic-names), Paikannimet 2020, obtained 09/2026 | CC BY 4.0 | National Land Survey of Finland |
| [Multi-source National Forest Inventory raster maps 2023](https://kartta.luke.fi/index-en.html) (canopy height) | CC BY 4.0 | Natural Resources Institute Finland (Luke) |

The [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/) attribution applies to these inputs and their derived geographic content. The project selected reaches, cropped and transformed layers, and computed gridded terrain and safety products. The GIS downloads are not redistributed. World descriptors, priors, safety surfaces, task masks and the
Oulankajoki terrain arrays in `data/oulankajoki_inputs_018/` are this project's processing of these sources.

## Software (installed dependencies, not included)

NumPy, SciPy, Shapely, Pillow, Matplotlib and pytest, each under its own licence.

## Not included

| component | licence |
|---|---|
| Unreal Engine 5.2.1 and the packaged worlds | Epic Games Unreal Engine EULA |
| Project AirSim 1.0.1 | MIT; packaged components keep their own licences |
| `nvidia/segformer-b4-finetuned-ade-512-512` and the water head fine-tuned from it | NVIDIA Source Code License for SegFormer, non-commercial (research or evaluation) use only |

## Distribution boundary

Only project source and derived research outputs are included. The rendered scenes use [Poly Haven CC0 assets](https://polyhaven.com/en/license) for vegetation, rocks, terrain materials and sky. Rendered footage and research figures are distinct from source assets and engine binaries.

The [Project AirSim release](https://github.com/iamaisim/ProjectAirSim/releases/tag/v1.0.1) pairs the simulator with Python client 1.0.2. No plugin binaries or packaged worlds are distributed. [Epic's Unreal Engine licence, section 4](https://www.unrealengine.com/eula/unreal) distinguishes rendered non-engine products from runnable packages. The release includes rendered captures and project-authored integration source. Engine code, plugin source, cooked worlds and editable scene assets remain external.

Multi-UAV Semantic River Survey uses Unreal® Engine. Unreal® is a trademark or registered trademark of Epic Games, Inc. in the United States of America and elsewhere.

Unreal® Engine, Copyright 1998 – 2026, Epic Games, Inc. All rights reserved.

The [base model card](https://huggingface.co/nvidia/segformer-b4-finetuned-ade-512-512) links to the [SegFormer licence](https://github.com/NVlabs/SegFormer/blob/master/LICENSE). The model and fine-tuned derivatives require separate review under its research and evaluation terms. Do not distribute weights, training frames or source GIS downloads under the repository MIT licence. No rights determination for unverified third-party materials is implied.
