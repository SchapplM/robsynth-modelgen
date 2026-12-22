# Repository conventions

## Language

- **Write all new code, comments and documentation in English.** This applies to new files and also to new code added to an existing file.
- **Do not translate existing code, comments or documentation.** The history of these repositories is largely German. Rewriting it produces large, noisy diffs that bury the actual change and make `git blame` useless. Leave existing German text untouched, even while editing the code around it.
- **Write commit messages in English.** Keep the subject prefix in square brackets that the history already uses, for example: `[SerRob] Fix plot for vector-valued mode setting`.

This convention was introduced on 2026-08-15. Everything committed before that date is German by default; that is expected and must not be "fixed".

## Every worksheet exists twice: `.mw` and `.mpl`

The maintainer works in the Maple GUI on the worksheet (`.mw`, an XML file), runs and inspects the code there, and exports it to the `.mpl` file that the batch generation reads (`robot_codegen_maple_batch.sh` passes the `.mpl` files to the command-line Maple). Both files are committed and both have to carry the same code; `scripts/robot_codegen_maple_create_mpl.sh` does the export through GUI automation (`xmaple`, `xte`) and is not usable without a display.

**An agent therefore edits both files by hand, with the same change.** The `.mw` stores the code inside `<EC-CodeEditor>` elements and inside `<Text-field style="Maple Input">` elements, with these differences to the plain text of the `.mpl`:

| in the `.mpl` | in the `.mw` |
|---|---|
| `&` `<` `>` `"` | `&amp;` `&lt;` `&gt;` `&quot;` |
| `\` (e.g. in `\n` of a printf) | `\134` |
| a non-ASCII character | the octal escapes of its UTF-8 bytes, `ä` becomes `\303\244` |

A line that is the last one of a code element has no trailing newline inside the element, so an anchor for a textual replacement must not end in one.

**`scripts/check_mw_mpl_sync.py` compares the two** and reports code lines that exist in only one of them. Run it on every worksheet that was changed, before committing; without arguments it checks all worksheets of the repository (38 of 39 are in sync, `robot_implicit_contraints_rotmat_dynamics_worldframe_par12_reg2.mw` has an old stray line `JSFH`).

The Maple of this computer is in `MAPLE_BIN.env` (untracked, `/opt/maple2024/bin/maple`), and `robotics_repo_path` (untracked) points at the robotics repository. A fresh worktree has neither, and the code generation then stops with "Pfad zur Maple-Binary weder in Umgebungsvariable MAPLE_BIN, noch in Linkdatei ... gegeben"; copy both files from the main checkout into the worktree.
