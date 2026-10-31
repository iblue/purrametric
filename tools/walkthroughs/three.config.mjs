// Bundles three.js into one classic script, as the pages also open from the disk, where a browser loads no modules.
import { join } from 'node:path';

export default {
  logLevel: 'warn',
  build: {
    lib: {
      entry: join(process.cwd(), 'node_modules/three/build/three.module.js'),
      name: 'THREE',
      formats: ['iife'],
      fileName: () => 'three.js',
    },
    outDir: process.env.PM_DOCS_OUT,
    emptyOutDir: false,
  },
};
