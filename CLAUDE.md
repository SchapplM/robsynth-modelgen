# Repository conventions

## Language

- **Write all new code, comments and documentation in English.** This applies to new files and also to new code added to an existing file.
- **Do not translate existing code, comments or documentation.** The history of these repositories is largely German. Rewriting it produces large, noisy diffs that bury the actual change and make `git blame` useless. Leave existing German text untouched, even while editing the code around it.
- **Write commit messages in English.** Keep the subject prefix in square brackets that the history already uses, for example: `[SerRob] Fix plot for vector-valued mode setting`.

This convention was introduced on 2026-08-15. Everything committed before that date is German by default; that is expected and must not be "fixed".
