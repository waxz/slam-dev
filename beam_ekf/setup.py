from Cython.Build import cythonize
from setuptools import Extension, setup
import numpy as np

setup(ext_modules=cythonize(Extension("beam_ekf", ["beam_ekf.pyx"], include_dirs=[np.get_include()], extra_compile_args=["-O3", "-march=native"])))
