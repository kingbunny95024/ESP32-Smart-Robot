# Horizon grid: publication authorized

Rama Raju Vittal Budatha, the project owner, confirms that he created the original Horizon grid, edited it with Samsung AI and authorizes publication of the [embedded image](../firmware/TX_Controller/RobotBackdrop.h) in this project. This records the creator's declaration, not an independent copyright determination. The [firmware MIT license](../LICENSE) does not cover artwork or grant a separate license to reuse the grid.

## Source verification

- The private 580 x 328 background-source.png has SHA-256 326b7ad0c74b2319677fd47822be614a688f8a5827978df6ad485e2d675898f6. Metadata records Photo Assist editing, not a redistribution grant.
- The local tools/horizon-wide/prepare_background.py crops four pixels per side, fits to 320 x 184 with Lanczos, then dithers to RGB332. A read-only reconstruction matched all 58,880 pixel values in the public header. This identifies the source file, not its creator. Neither the source PNG nor the conversion tools are added here.
