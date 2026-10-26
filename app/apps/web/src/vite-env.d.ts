// The variables of the environment the build of the web app reads.

interface ImportMetaEnv {
  /** `http` where the development server runs the native kernel for its pages (`npm run dev:native`), else unset. */
  readonly VITE_KERNEL?: string;
}
