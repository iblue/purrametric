// Text files that tests import with the suffix `?raw`: the import is the content of the file.
declare module '*?raw' {
  const content: string;
  export default content;
}
