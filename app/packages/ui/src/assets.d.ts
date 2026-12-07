// Files imported by modules. Images: the bundler turns the import into the URL of the file.
declare module '*.svg' {
  const url: string;
  export default url;
}

// Text files that tests import with the suffix `?raw`: the import is the content of the file.
declare module '*?raw' {
  const content: string;
  export default content;
}
