// The variables of the environment the build of the web app reads.

interface ImportMetaEnv {
  /** `http` where the development server runs the native kernel for its pages (`npm run dev:native`), else unset. */
  readonly VITE_KERNEL?: string;
}

/**
 * The build of the application, which the configuration of the build puts in: its version, the commit it was built
 * from (none where git could not tell), whether its files had changes not committed, and when it was built.
 */
declare const PM_BUILD: {
  readonly version: string;
  readonly commit: string | null;
  readonly modified: boolean;
  readonly builtAt: number;
};
