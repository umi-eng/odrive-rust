# Changelog

## [Unreleased]

## v0.2.0

- Update defmt to v1.1.
- Rename `defmt-1` feature to `defmt`.
- Store an `embedded_can::StandardId` internally so conversions to and from `embedded_can` are infallible.
- Add a manual `defmt::Format` implementation for `Id`.
- Fix broken doc links and crate name references in comments.

## v0.1.0

- Initial release.
