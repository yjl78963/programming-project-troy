"""Opt-in local-host spans; elapsed wall time is never simulation time or summed CPU."""
import functools
import inspect
import json
import os
from pathlib import Path
import socket
import threading
import time

_streams = {}
_lock = threading.Lock()


def measure(stage):
    def decorate(function):
        signature = inspect.signature(function)
        @functools.wraps(function)
        def measured(*args, **kwargs):
            directory = os.environ.get('TROY_PIPELINE_TIMING_DIR')
            idle_poll = (stage.endswith('.callback') and args and
                hasattr(args[0], 'last_key') and hasattr(args[0], 'done') and
                (getattr(args[0], 'pending', None) is None or args[0].done == args[0].last_key))
            if not directory or idle_poll:
                return function(*args, **kwargs)
            # Extract only correlation metadata, never retain clouds/images.
            tick = stamp = None
            bound = signature.bind(*args, **kwargs).arguments
            tick = bound.get('tick')
            for value in (*args, *kwargs.values()):
                if hasattr(value, 'tick'):
                    tick = int(value.tick)
                    if hasattr(value, 'stamp_ns'):
                        stamp = value.stamp_ns
                    elif hasattr(value, 'header'):
                        stamp = value.header.stamp.sec*10**9+value.header.stamp.nanosec
                    break
                if hasattr(value, 'header'):
                    stamp = value.header.stamp.sec*10**9+value.header.stamp.nanosec
            if tick is None and 'tick' in kwargs:
                tick = kwargs['tick']
            received = None
            if args:
                pending = getattr(args[0], 'pending', None)
                if tick is None and isinstance(pending, tuple) and len(pending) == 2 and hasattr(pending[0], 'tick'):
                    ego, received = pending
                    tick = int(ego.tick)
                    stamp = ego.header.stamp.sec*10**9+ego.header.stamp.nanosec
                elif tick is None and isinstance(pending, dict) and pending:
                    ego, received = next(iter(pending.values()))
                    tick = int(ego.tick)
                    stamp = ego.header.stamp.sec*10**9+ego.header.stamp.nanosec
                elif tick is None and hasattr(args[0], 'ego') and getattr(args[0], 'ego') is not None:
                    ego = args[0].ego
                    tick = int(ego.tick)
                    stamp = ego.header.stamp.sec*10**9+ego.header.stamp.nanosec
            start = time.monotonic_ns()
            cpu = time.thread_time_ns()
            error = None
            result = None
            try:
                result = function(*args, **kwargs)
                return result
            except Exception as failure:
                error = type(failure).__name__
                raise
            finally:
                end = time.monotonic_ns()
                record = dict(stage=stage, tick=tick, stamp_ns=stamp,
                    start_ns=start, end_ns=end, elapsed_ms=(end-start)/1e6,
                    ego_received_to_callback_end_ms=(end/1e9-received)*1000 if received is not None else None,
                    thread_cpu_ms=(time.thread_time_ns()-cpu)/1e6,
                    pid=os.getpid(), thread=threading.get_ident(), host=socket.gethostname(),
                    run_id=os.environ.get('TROY_EVALUATION_RUN_ID'),
                    reason=getattr(result, 'reason', None), error=error,
                    input_name=bound.get('name'))
                try:
                    with _lock:
                        key = (directory, os.getpid())
                        if key not in _streams:
                            _streams[key] = (Path(directory)/f'spans-{os.getpid()}.jsonl').open('x', buffering=1)
                        _streams[key].write(json.dumps(record, allow_nan=False)+'\n')
                except (OSError, ValueError):
                    # Instrumentation must not change a safety result.
                    pass
        return measured
    return decorate
