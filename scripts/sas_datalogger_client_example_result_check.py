#!/bin/python3

# Copyright (c) 2012-2026 Murilo Marques Marinho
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
#
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#
# ################################################################

"""Check the files that the datalogger saved while one of the example clients was running.

Run it in the folder with the files. It ends with an error if a file does not have what the examples log.
"""

import pathlib

import numpy as np
import scipy.io


def check(filename):
    data = scipy.io.loadmat(filename)
    for name, samples in data.items():
        print(f"For element = {name}, the stored value was {samples}")
        if isinstance(samples, np.ndarray):
            print(f"With shape = {samples.shape}")

    # The matrix is 3x4 in the C++ example and 4x3 in the Python example, and has the same numbers row by row
    shape = data["A"].shape[1:]
    assert sorted(shape) == [3, 4], f"The samples of A have the shape {shape}"
    assert (data["A"] == np.arange(1, 13).reshape(shape)).all(), "The samples of A are wrong"
    assert (data["v"].reshape(-1, 5) == [1, 5, 10, 15, 20]).all(), "The samples of v are wrong"
    assert all(text == "Hello world!" for text in data["value_string"]), "The samples of value_string are wrong"


def main():
    filenames = sorted(pathlib.Path.cwd().glob("*.mat"))
    if not filenames:
        raise SystemExit(f"There are no .mat files in {pathlib.Path.cwd()}")
    for filename in filenames:
        print(f"Checking {filename}")
        check(filename)
    print(f"The examples were logged correctly in {len(filenames)} file(s).")


if __name__ == "__main__":
    main()
