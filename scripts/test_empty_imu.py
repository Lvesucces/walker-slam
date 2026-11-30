#!/usr/bin/env python3
"""Compile the actual upstream IMU processing header against existing build flags."""
import pathlib,shlex,subprocess
root=pathlib.Path(__file__).resolve().parents[1]
build=root/'build/fast_lio'
values={}
for line in (build/'CMakeFiles/fastlio_mapping.dir/flags.make').read_text().splitlines():
    if ' = ' in line:
        k,v=line.split(' = ',1);values[k]=shlex.split(v)
tokens=shlex.split((build/'CMakeFiles/fastlio_mapping.dir/link.txt').read_text())
libraries=[];skip=False
for t in tokens[1:]:
    if skip:skip=False;continue
    if t=='-o':skip=True;continue
    if t.endswith('.o') or t.startswith(('-O','-std=')) or t=='-DNDEBUG':continue
    libraries.append(t)
out=root/'build/tests/empty_imu'
result=subprocess.run(['g++','-std=c++17','-O0','-g0','-fPIC','-fopenmp',
                *values['CXX_DEFINES'],*values['CXX_INCLUDES'],
                str(root/'tests/test_empty_imu.cpp'),'-o',str(out),*libraries],
               cwd=build)
if result.returncode: raise SystemExit(result.returncode)
raise SystemExit(subprocess.run([str(out)]).returncode)
