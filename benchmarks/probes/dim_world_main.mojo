"""ROADMAP 17.107 probe: entry point of `dim_world_bench` (the scenes are
imported by `dim_world_icount`, so the bench has no `main` of its own)."""

from dim_world_bench import bench


def main() raises:
    bench()
