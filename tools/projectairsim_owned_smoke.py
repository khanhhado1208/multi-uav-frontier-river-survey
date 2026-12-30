import os,signal,subprocess,time
from pathlib import Path
def stop_owned(proc):
    """Terminate only the process group created by this supervisor."""
    if proc is None or proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGTERM)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait(timeout=5)

def sample_resources(*processes):
    """Sample owned process groups and host headroom; never inspect private argv."""
    groups = {p.pid for p in processes if p is not None}
    ps = subprocess.run(
        ["ps", "-eo", "pgid=,rss="], capture_output=True, text=True, check=True
    )
    rss = sum(
        int(line.split()[1])
        for line in ps.stdout.splitlines()
        if line.split() and int(line.split()[0]) in groups
    )
    available = next(
        int(line.split()[1])
        for line in Path("/proc/meminfo").read_text().splitlines()
        if line.startswith("MemAvailable:")
    )
    try:
        gpu = subprocess.run(
            [
                "nvidia-smi",
                "--query-gpu=memory.used,utilization.gpu",
                "--format=csv,noheader,nounits",
            ],
            capture_output=True,
            text=True,
            timeout=5,
        )
        gpu_note, gpu_exit = gpu.stdout.strip(), gpu.returncode
    except (OSError, subprocess.TimeoutExpired) as error:
        # A missing utilization sample is not a GPU-readiness verdict. The
        # independent preflight, owned-process, RAM and time guards remain.
        gpu_note, gpu_exit = "SAMPLING_UNAVAILABLE: " + str(error), None
    return {
        "monotonic_ns": time.monotonic_ns(),
        "owned_group_rss_kib": rss,
        "host_available_kib": available,
        "gpu_memory_mib_and_utilization_percent": gpu_note,
        "gpu_query_exit": gpu_exit,
    }
