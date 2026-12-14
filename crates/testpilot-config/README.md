# testpilot-config

This crate contains the code to process the TOML and CSV file of `testpilot`.

The public interface is:

```rust
pub fn open(path: impl AsRef<Path>) -> Result<ReplayFiles, InputError>
```

Where `path` is the location of the input files and the result is the parsed
configuration with a reference to the next CSV row.
