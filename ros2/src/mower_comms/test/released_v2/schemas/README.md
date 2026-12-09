The JSON in this directory is copied verbatim from `xtech/definitions-open-mower`
commit `54e21ba31e932daf991f7abac2eabb186ba5d841`, the services gitlink for
firmware `v1.4.0`, `v1.4.1`, and `v1.4.2`. The four files are identical in
`v1.4.3` services commit `ba6ff13121a1de104f7ba682b1e1537e8dda5a33`.
`v1.5.0` services commit `8100dec532c4226a780f7b4b1c2cb01d1a225568` still
uses the same Meta, DiffDrive and Mower files and its BMS v2 file is identical
to the checkout's pinned schema. Emergency, Power, Imu and HighLevel are
unchanged across all these service revisions.

The fixtures use the pinned xbot generator and Linux transport, so they
advertise the original type, version and schema and use the original field
encodings in both directions. The original ESC status byte definitions are
in `src/drivers/motor/motor_driver.hpp` in the released firmware repository.

The copied definitions are distributed under their original MIT license.
