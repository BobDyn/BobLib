"""Batching may share runtime setup, but never mix initialization parameters."""
from pathlib import Path

import pytest
from benchmark_native_ggv import ray
from benchmark_native_ggv_batches import batches


def test_batch_partition_preserves_jobs_and_initialization_configurations():
    jobs = [(i,v,a) for i,(v,a) in enumerate(
        (v,a) for v in (5,10,15,25,41.5) for a in (0,90,180,270))]
    for workers in (1,2,3,8,30):
        groups = batches(jobs, workers)
        assert sorted(job for group in groups for job in group) == jobs
        assert all(len({min(job[1],15.) for job in group}) == 1 for group in groups)
        assert len(groups) <= max(3,workers)


def test_reuse_rejects_different_initial_velocity_before_reset():
    class System:
        def read(self, names):
            return {'initialVel': 5.}

        def restore_frozen(self, checkpoint):
            raise AssertionError('Wrong configuration must not be touched')

    with pytest.raises(ValueError, match='initial-velocity'):
        ray(Path('/unused'), 25., 0., 30., .05, system=System(), checkpoint=object())
