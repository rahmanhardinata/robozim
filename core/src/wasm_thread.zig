//! Single-threaded replacement for MuJoCo's src/engine/engine_thread.cc on
//! wasm32-wasi (no std::thread there). Mirrors the original behaviour when no
//! thread pool exists: tasks run in order on the calling thread.
//! See docs/DECISIONS.md D-004.

const Task = *const fn (m: ?*const anyopaque, d: ?*anyopaque, arg: ?*anyopaque, thread_id: c_int, task_id: c_int) callconv(.c) void;

export fn mju_threadpool(d: ?*anyopaque, nthread: c_int) void {
    _ = .{ d, nthread }; // no threads on wasm: leave d->threadpool == 0
}

export fn mju_numThread(d: ?*const anyopaque) c_int {
    _ = d;
    return 1; // original: ctx ? ThreadCount()+1 : 1
}

export fn mju_dispatch(m: ?*const anyopaque, d: ?*anyopaque, func: Task, arg: ?*anyopaque, ntask: c_int) void {
    var i: c_int = 0;
    while (i < ntask) : (i += 1) func(m, d, arg, 0, i);
}
