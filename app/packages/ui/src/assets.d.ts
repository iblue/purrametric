// Images imported by modules: the bundler turns the import into the URL of the file.
declare module '*.svg' {
  const url: string;
  export default url;
}
