#!/usr/bin/python
from setuptools import setup, find_packages

with open("README.md", "r") as fh:
   long_description = fh.read()

# Vendored copy (no .git): version pinned to upstream tag v0.1.2,
# commit b2a720710bde19e56d98778f13d6cfe75666c432 of github.com/cvxgrp/fastpathplanning
VERSION_FROM_GIT_TAG = "0.1.2"

setup(
    name="fastpathplanning",
    version=VERSION_FROM_GIT_TAG,  # Required
    setup_requires=["setuptools>=18.0"],
    packages=find_packages(exclude=["notebooks"]),  # Required
    install_requires=[
        "numpy >= 1.17.5",
        "scipy",
        "cvxpy",
        "networkx",
    ],
    description="An algorithm for path planning in sequences of safe boxes",
    long_description=long_description,
    long_description_content_type="text/markdown",
    url="https://github.com/cvxgrp/fpp.py",
    classifiers=[
        "Programming Language :: Python :: 3",
    ],
    authors=[ "Tobia Marcucci", "Parth Nobel"],
    author_emails=["tobiam@mit.edu", "ptnobel@stanford.edu"],
)
