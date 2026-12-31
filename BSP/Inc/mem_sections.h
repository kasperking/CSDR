/**
  * @file  mem_sections.h
  * @brief Placement of large buffers in the AXI SRAM (RAM_D1).
  *
  *  .DMA_SRAM   not cacheable: SAI buffers, anything a DMA reads or writes.
  *  .cached_ram cacheable (MPU region 2, main.c): CPU-only buffers.  Drawing in
  *              non-cacheable RAM costs an AXI access per pixel, 3-5x slower.
  *              Never hand such a buffer to a DMA.
  */
#ifndef __MEM_SECTIONS_H
#define __MEM_SECTIONS_H

#define CACHED_RAM  __attribute__((aligned(32), section(".cached_ram")))

#endif
