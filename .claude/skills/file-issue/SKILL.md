---
name: file-issue
description: File a new APE issue in Linear in the house style (project, title, labels, Agent notes); only work an agent can do, never a hardware test. Use when you find a bug, follow-up or missing work outside the current task, or when the user asks to file an issue.
argument-hint: "[what to file]"
---

# File an APE issue

To file: `$ARGUMENTS` (or the work found in this session).

0. **Only work an agent can do.** File it only if Claude can finish and
   verify it with the device-free tools in CLAUDE.md. A hardware test
   (anything that needs Jacob on the wheel, pedals or screens) is never
   an issue: ask Jacob in chat what to try and what to look for, and
   stop here.
1. **Check for a duplicate.** Run `list_issues` (team APE) with a
   `query` of 2 or 3 key words. Also search the Done issues. If one
   matches, comment on it or name it instead of filing.
2. **Project:** use one of Vehicle dynamics, Tires, Force feedback and
   latency, Graphics, Tracks, Foundations and tooling, Local racing.
   There is no Audio project. Audio goes with what it serves (usually
   Vehicle dynamics or Local racing).
3. **Title:** one plain sentence of the symptom or the goal, with the
   car, track and numbers that pin it down. Examples: "Robot in the Golf
   GTI runs wide at Monza's Roggia chicane on every lap", "Golf GTI
   doesn't start below 0 °C: cranks at a mean of ~120 rpm at −10 °C and
   never catches".
4. **Description:** write it for Jacob, in short sentences. Say what
   happens, how to reproduce it with a device-free command, and what is
   wanted ("Wanted:" bullets). Say where it was found ("Found while
   landing APE-N"), and link related issues by ID. Put file lists,
   logs and plans at the end in a collapsible section:

   ```
   +++ Agent notes

   ...

   +++
   ```
5. **Labels:** Bug, Feature or Improvement. Never **Rig**. Leave the
   priority unset unless the user gives one.
6. **Create it:** `save_issue` (team APE, title, project, labels,
   description, `relatedTo` the issue it came from). Report its ID.
   If creating fails (the workspace hit its issue limit), do not retry.
   Put the follow-up in the current issue's closing comment under
   "Follow-ups (not filed: issue limit)" and tell the user.
