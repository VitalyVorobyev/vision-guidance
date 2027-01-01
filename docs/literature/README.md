# Literature Knowledge Base Protocol

`docs/literature/` stores curated, agent-readable paper summaries and research syntheses so design decisions and experiments in `vision-guidance` stay grounded in recent literature without re-inventing solved problems or repeating known failure modes.

## Structure

- [`INDEX.md`](INDEX.md) — Compact registry (`< 150` lines) read during agent onboarding (`AGENTS.md`). Maps every `LIT-NNN` entry to its status, topic, and project track (`G1`–`G6`, `L1`–`L5`, `R2`, `T1`–`T9`, `SIM`).
- `papers/<year>-<slug>.md` — Individual paper cards with YAML frontmatter and structured critical summaries.
- `topics/` — Syntheses by method: the question, the candidate methods with their equations, the choice for this library and its reason, and what was not verified. Read the one for a method before you implement it.

## Paper Card Schema

Every card under `papers/` starts with YAML frontmatter:

```yaml
---
id: LIT-001
title: "Full Paper Title"
authors: "First Author et al."
year: 2026
venue: "arXiv / Journal / Conference"
url: "https://arxiv.org/abs/..."
topics: [self-improvement, agent-memory]
status: summarized   # inbox | indexed | summarized | evaluated | integrated | rejected
relevance: high      # high | medium | watch
maps_to: [SIM]
---
```

And uses these five sections:

1. `## Core Problem & Claim`
2. `## Method / Key Mechanism`
3. `## Evidence & Limitations (Critical Read)`
4. `## Relevance to vision-guidance`
5. `## Actionable Hypotheses`

## Hygiene Rules

1. **Canonical links only:** Use clean DOI, arXiv, or publisher URLs — never commit tracking query strings such as `utm_source=`.
2. **Honesty over completeness:** Record only verified authors, venues, identifiers, and empirical numbers. Mark unverified or preprint-only claims explicitly.
3. **Close the loop:** When a paper inspires a change or an experiment, cite its `LIT-NNN` ID in the results file and update the card's `status` to `evaluated`, `integrated`, or `rejected` based on measured evidence.
4. **Validation:** Keep `INDEX.md` under 150 lines, with valid card frontmatter and cross-references.
