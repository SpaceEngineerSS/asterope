/* The catalog, the index and the two test frames, as the linker places
   them: the tables and one frame beside the code, the other frame in RAM,
   where a camera would deliver it. The paths are given by run.mjs. */
    .syntax unified

    .section .rodata.tables, "a"
    .balign 8
    .global catalog_start, catalog_end, index_start, index_end
catalog_start:
    .incbin CATALOG_FILE
catalog_end:
    .balign 8
index_start:
    .incbin INDEX_FILE
index_end:

    .section .frames, "a"
    .balign 4
    .global frame0
frame0:
    .incbin FRAME0_FILE

    .section .ramframes, "aw"
    .balign 4
    .global frame1
frame1:
    .incbin FRAME1_FILE

    .section .note.GNU-stack, "", %progbits
