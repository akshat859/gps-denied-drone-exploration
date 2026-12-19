# Motion handoff with capture staged on Linux

Declared 4 December 2026 after preserving the first clock-aware pair and before
new captures. The first fault run had a long gap in controller sends near map
handoff and aborted before the planned interruption. The repeat tests changing
the live capture directory from the Windows-backed workspace to private Ubuntu
temporary storage. This includes the handoff request and live audit files.
Copy completed captures and analysis back to fresh workspace directories.

Use the same code, isolated binary, room, model, thresholds, scripted segment,
gain and fault injection as the first pair. Complete and independently score
a new clean reference in the same live storage configuration before the new
fault run. Preserve every result. A pair can show whether the symptom recurs
with different storage. Attributing the first gap to one file operation would
still require timing that operation separately.
