# kmdnsp-direct
A self-contained implementation of the Direct algorithm for the 𝑘-Most Diverse Near-Shortest Paths (𝑘MDNSP) problem proposed in the paper "Most Diverse Near-Shortest Paths" (https://doi.org/10.1145/3474717.3483955).

## Algorithms

The direct  algorithm

## Tests

In order to run the program and test the algorithms you must first compile the source code. Before compliling, change the compiler the the paths in the Makefile. Then, in order to compile, simply

```sh
$ make
```

Then, in order to run the run.exec with the sample file:

```sh
$ ./run.exec -f sample_road.gr -s [SOURCE_NODE] -t [TARGET_NODE] -k [PATHS] -y [THRESHOLD]
```
The following table shows the possible values for each parameter.

| Parameter | Description | Values |
| --- | --- | --- |
| SOURCE_NODE | The source query node | [0,NUM_NODES) |
| TARGET_NODE | The target query node | [0,NUM_NODES) |
| PATHS | The number of requested result paths k | [1,+inf) |
| THRESHOLD | Length threshold θ | (0,+inf) |
