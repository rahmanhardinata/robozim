// Minimal WASI (wasi_snapshot_preview1) shim for simbot.wasm.
// Only what the module imports (checked with `Module.imports`): there is no
// filesystem, no args, no env. fd 1/2 are forwarded to the console.
// This is plumbing, not simulation logic.

const ESUCCESS = 0, EBADF = 8, ENOSYS = 52;

export class ProcExit extends Error {
  constructor(code) { super(`wasm proc_exit(${code})`); this.code = code; }
}

/** @param {() => WebAssembly.Memory} getMemory @param {(fd:number, text:string)=>void} onWrite */
export function makeWasiImports(getMemory, onWrite) {
  const view = () => new DataView(getMemory().buffer);
  const bytes = () => new Uint8Array(getMemory().buffer);
  const decoder = new TextDecoder();
  const lineBuf = { 1: '', 2: '' };
  const write = onWrite || ((fd, text) => (fd === 2 ? console.warn : console.log)('[simbot]', text));

  return {
    wasi_snapshot_preview1: {
      environ_sizes_get(countPtr, sizePtr) {
        const v = view(); v.setUint32(countPtr, 0, true); v.setUint32(sizePtr, 0, true);
        return ESUCCESS;
      },
      environ_get() { return ESUCCESS; },

      clock_time_get(id, _precision, outPtr) {
        // id 0 = realtime (ns since epoch), others = monotonic (ns)
        const ns = id === 0 ? BigInt(Date.now()) * 1000000n
                            : BigInt(Math.round(performance.now() * 1e6));
        view().setBigUint64(outPtr, ns, true);
        return ESUCCESS;
      },

      fd_write(fd, iovs, iovsLen, nwrittenPtr) {
        if (fd !== 1 && fd !== 2) return EBADF;
        const v = view(), mem = bytes();
        let total = 0, text = '';
        for (let i = 0; i < iovsLen; i++) {
          const ptr = v.getUint32(iovs + i * 8, true);
          const len = v.getUint32(iovs + i * 8 + 4, true);
          text += decoder.decode(mem.subarray(ptr, ptr + len), { stream: true });
          total += len;
        }
        // line-buffer so one console entry == one line
        lineBuf[fd] += text;
        let nl;
        while ((nl = lineBuf[fd].indexOf('\n')) >= 0) {
          write(fd, lineBuf[fd].slice(0, nl));
          lineBuf[fd] = lineBuf[fd].slice(nl + 1);
        }
        v.setUint32(nwrittenPtr, total, true);
        return ESUCCESS;
      },

      // No files: report "bad fd" / "not supported" so libc degrades gracefully.
      fd_fdstat_get(fd, outPtr) {
        if (fd > 2) return EBADF;
        const v = view();
        v.setUint8(outPtr, 2);                            // filetype: character device
        v.setUint16(outPtr + 2, 0, true);                 // flags
        v.setBigUint64(outPtr + 8, 0x1fffffffn, true);    // rights base
        v.setBigUint64(outPtr + 16, 0x1fffffffn, true);   // rights inheriting
        return ESUCCESS;
      },
      fd_fdstat_set_flags() { return ENOSYS; },
      fd_prestat_get() { return EBADF; },       // no preopened dirs: ends libc's scan
      fd_prestat_dir_name() { return EBADF; },
      fd_read() { return EBADF; },
      fd_seek() { return EBADF; },
      fd_close() { return ESUCCESS; },
      path_open() { return ENOSYS; },

      proc_exit(code) { throw new ProcExit(code); },
    },
  };
}
