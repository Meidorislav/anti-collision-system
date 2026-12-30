const { readFileSync } = require("node:fs");
const { WASI } = require("node:wasi");

const wasi = new WASI({ version: "preview1", returnOnExit: true });
const moduleUnderTest = new WebAssembly.Module(readFileSync(process.argv[2]));
const instance = new WebAssembly.Instance(moduleUnderTest, {
    wasi_snapshot_preview1: wasi.wasiImport,
});
process.exitCode = wasi.start(instance);
