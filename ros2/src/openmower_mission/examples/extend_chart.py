"""Add the example passive state to an OpenMower chart for viewing or editing."""

import argparse
from pathlib import Path
from xml.etree import ElementTree


def create_example(source, output):
    """Write a chart that routes Ready through InspectIdle on the idle_entered event."""
    document = ElementTree.parse(source)
    root = document.getroot()
    ready = root.find("./State[@name='Ready']")
    if ready is None or ready.find("./Transition[@from='idle_entered']") is not None:
        raise ValueError("The chart needs a Ready state without an existing idle extension.")
    ElementTree.SubElement(ready, "Transition", {"from": "idle_entered", "to": "InspectIdle"})
    state = ElementTree.SubElement(root, "State", {
        "name": "InspectIdle", "type": "cpp", "class": "openmower_mission/IdleInspection",
    })
    for name, target in [
        ("inspection_finished", "Ready"),
        ("fault", "Paused"),
        ("hardware_trip", "Emergency"),
        ("Shutdown", "Shutdown"),
    ]:
        ElementTree.SubElement(state, "Transition", {"from": name, "to": target})
    ElementTree.indent(document, "  ")
    document.write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    #: Command-line interface for selecting source and destination charts.
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chart", type=Path)
    parser.add_argument("output", type=Path)
    #: Paths for this chart conversion.
    options = parser.parse_args()
    create_example(options.chart, options.output)
