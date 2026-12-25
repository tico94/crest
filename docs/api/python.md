# Python API

The package `crest` drives the C++ applications, resolves configuration files, recomputes metrics, draws figures, and prepares Blender renders; it never re-implements estimation.
`crest.api` has one function per command of the command-line interface ([CLI](../cli.md)); the other modules are the building blocks those functions use.

## `crest.api`

::: crest.api
    options:
      show_root_heading: false

## Configuration and data

::: crest.config

::: crest.datasets

::: crest.robot

::: crest.io.binary

::: crest.io.measurements

::: crest.io.tables

## Synthesis, estimation, evaluation

::: crest.synthesis

::: crest.estimate

::: crest.runner

::: crest.metrics

::: crest.lie

::: crest.compare

::: crest.paper

## Ground truth with MATLAB

::: crest.gt

## Figures and renders

::: crest.plotting

::: crest.blender

::: crest.blender.scene

::: crest.blender.driver
