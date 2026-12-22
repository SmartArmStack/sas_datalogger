# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_datalogger.
#
#    sas_datalogger is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_datalogger is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_datalogger.  If not, see <https://www.gnu.org/licenses/>.
"""Tests of the window that plots what is logged, without a display."""

import importlib.util
import os
import pathlib

import numpy as np
import pytest
import rclpy
from rclpy.utilities import try_shutdown

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

pytest.importorskip("PyQt6", reason="The window needs the packages of docker/install.sh")
pytest.importorskip("pyqtgraph", reason="The window needs the packages of docker/install.sh")
pytest.importorskip("qdarktheme", reason="The window needs the packages of docker/install.sh")

from PyQt6.QtWidgets import QApplication  # noqa: E402
from sas_datalogger.realtime_graph import RealtimeGraph  # noqa: E402

from sas_msgs.msg import LogDatum  # noqa: E402


@pytest.fixture(scope="module")
def application():
    """Create the one application that Qt allows in a process."""
    yield QApplication.instance() or QApplication([])


@pytest.fixture
def open_window(application):
    """Provide a function that opens the node's window, and only updates it when a test asks for it."""
    path = pathlib.Path(__file__).parent.parent / "scripts" / "sas_datalogger_gui_node.py"
    spec = importlib.util.spec_from_file_location("sas_datalogger_gui_node", path)
    assert spec is not None and spec.loader is not None
    gui_node = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(gui_node)
    windows = []

    def open_window(*ros_arguments):
        rclpy.init(args=["--ros-args", *ros_arguments])
        windows.append(gui_node.DataloggerWindow())
        windows[-1].timer_.stop()
        return windows[-1]

    yield open_window
    try_shutdown()
    for window in windows:
        window.datalogger_spin_thread.join(timeout=10)
        window.close()


def log(window, name, value):
    """Give the window a value as the C++ client sends it."""
    if isinstance(value, str):
        message = LogDatum(name=name, strvalue=value)
    elif isinstance(value, np.ndarray):
        message = LogDatum(name=name, layout=value.shape, value=value.flatten(order="F").tolist())
    else:
        message = LogDatum(name=name, value=value)
    window.datalogger.log_callback(message)


def curves(graph):
    """Return the values that each line of a plot shows, from the oldest to the newest."""
    return [line.getData()[1].tolist() for line in graph.plot_data]


def test_plots_numbers_and_vectors(open_window, capsys):
    window = open_window()
    capsys.readouterr()
    for sample in (1.0, 2.0):
        log(window, "matrix", sample * np.arange(12.0).reshape(3, 4))
        log(window, "text", "hello")
        log(window, "column", sample * np.array([[1.0], [2.0], [3.0]]))
        log(window, "row", sample * np.array([[4.0, 5.0]]))
        log(window, "vector", [6.0 * sample, 7.0 * sample])
        log(window, "number", [8.0 * sample])
        window._timer_callback()

    assert {name: curves(graph) for name, graph in window.realtime_graphs_dict.items()} == {
        "column": [[1.0, 2.0], [2.0, 4.0], [3.0, 6.0]],
        "row": [[4.0, 8.0], [5.0, 10.0]],
        "vector": [[6.0, 12.0], [7.0, 14.0]],
        "number": [[8.0, 16.0]],
    }
    assert window.widget_layout.count() == 4
    assert capsys.readouterr().out == "", "An update failed, and its error was only printed"


def test_plots_only_the_chosen_values(open_window):
    window = open_window("-p", "whitelist:=['a', 'c']")
    for name in ("a", "b", "c"):
        log(window, name, [1.0])
    window._timer_callback()
    assert sorted(window.realtime_graphs_dict) == ["a", "c"]
    assert window.widget_layout.count() == 2


def test_graph_keeps_the_latest_values(application):
    graph = RealtimeGraph("title", lims=(-1.0, 1.0), max_queue_size=3)
    for i in range(5):
        graph.update([float(i), -10.0 * i])
    assert curves(graph) == [[2.0, 3.0, 4.0], [-20.0, -30.0, -40.0]]
    assert graph.lims == [-40.0, 4.0]


def test_graph_refuses_another_number_of_values(application):
    graph = RealtimeGraph("title")
    graph.update([1.0, 2.0])
    with pytest.raises(ValueError, match="length cannot change"):
        graph.update([1.0, 2.0, 3.0])
