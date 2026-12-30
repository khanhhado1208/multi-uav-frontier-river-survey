"""Explicit isolated workspace paths for prospective corridor qualification.

Variant names are a closed set. The validated 1km world and the unadmitted
2km candidate have separate editable projects, maps, inputs and packages.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def layout(variant):
    """Return paths for an allowed engineering stage; reject arbitrary targets."""
    if variant == "qualifier":
        folder, package, inputs, map_name, prefix, length = (
            "corridor-qualifier-007",
            "packaged-qualifier-007",
            "qualifier_inputs_01",
            "OunasjokiQualifier007",
            "qualifier",
            1000,
        )
    elif variant == "candidate2000":
        folder, package, inputs, map_name, prefix, length = (
            "corridor-candidate-007",
            "packaged-candidate-007",
            "candidate_inputs_01",
            "OunasjokiCandidate007",
            "candidate",
            2000,
        )
    else:
        raise ValueError("Unknown isolated corridor variant: " + str(variant))
    evidence = ROOT / "results/analysis/CORRIDOR-SCREEN-007"
    return dict(
        project=ROOT / ".cache/survey" / folder / "HadoRiverPilot006",
        package=ROOT / ".cache/survey" / folder / package / "Linux",
        inputs=evidence / inputs,
        map="/Game/" + map_name,
        assets="/Game/"
        + ("Qualifier007" if variant == "qualifier" else "Candidate007"),
        plan=evidence / (prefix + "_capture_plan_01.json"),
        config_prefix=prefix,
        core_length_m=length,
    )
