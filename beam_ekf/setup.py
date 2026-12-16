from Cython.Build import cythonize
from setuptools import Extension, setup
import numpy as np

setup(ext_modules=cythonize([Extension(n, [n + ".pyx"], include_dirs=[np.get_include()], extra_compile_args=["-O3", "-march=native"]) for n in ("beam_ekf", "beam_slam", "scanmatch")]))
