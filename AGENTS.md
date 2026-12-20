# Development rules

These rules apply to AI agents and human contributors.

**New AI agents:** read [.ai_journal/long_term/README.md](.ai_journal/long_term/README.md) for the current state and lessons learned.

1. **Prioritize buildable designs.** A mechanically buildable design takes precedence over a conceptual illustration.
2. **Never invent part identifiers or assume part compatibility.** Take identifiers from a catalog, a Studio/LDraw file, or the physical part. If an identifier cannot be verified, leave it blank and say so in the notes.
3. **Identify unverified assumptions.** Mark each one `UNVERIFIED:` and state what would verify it.
4. **Preserve modularity.** A subsystem depends on another only through a documented interface.
5. **Document interfaces and dimensional constraints.** Follow [docs/interface_standards.md](docs/interface_standards.md).
6. **Distinguish digital validation from physical testing.** Use the validation levels in [docs/design_standards.md](docs/design_standards.md#validation-levels). Never report a digital check as a test result.
7. **Provide reproducible calculations.** State inputs, units, equations, and assumptions, or commit the script that produced the result.
8. **Stay in scope.** Do not modify unrelated subsystems without authorization.
9. **Maintain traceability.** Models, specifications, and bills of materials share a subsystem name and revision. Update them together.
10. **Physical testing is the final authority on mechanical performance.** When a test contradicts a calculation or model, correct the calculation or model.

## Working constraints

- Do not create placeholder CAD files. An empty directory is preferable to a fake model.
- Treat `.io` files as binary: never edit or merge them as text. Make programmatic changes to the LDraw export, and note that the `.io` file must then be regenerated in Studio.
- Do not fix vehicle dimensions or mounting patterns until the transmission architecture is final.
- Do not select a controller, communication protocol, or motor architecture until the hardware inventory and control requirements exist.
- Do not enable Git LFS without the owner's approval. See [docs/architecture.md](docs/architecture.md#git-lfs-recommendation).
- Prefer NumPy, SciPy, Matplotlib, and pytest. Justify any other dependency.
