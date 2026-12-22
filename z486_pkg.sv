//
// z486x Package — Shared Paging & Physical Memory Classification Constants
//
package z486_pkg;





// Page table entry format (PDE and PTE have same format)
// Bits: [31:12] = frame address, [11:9] = avail, [8] = G, [7] = PS/0,
//       [6] = D, [5] = A, [4] = PCD, [3] = PWT, [2] = U/S, [1] = R/W, [0] = P
localparam PTE_P   = 0;   // Present
localparam PTE_RW  = 1;   // Read/Write
localparam PTE_US  = 2;   // User/Supervisor
localparam PTE_PWT = 3;   // Page Write-Through
localparam PTE_PCD = 4;   // Page Cache Disable
localparam PTE_A   = 5;   // Accessed
localparam PTE_D   = 6;   // Dirty

// Page fault error code bits
localparam PF_P = 0;      // 0=not present, 1=protection violation
localparam PF_W = 1;      // 0=read, 1=write
localparam PF_U = 2;      // 0=supervisor, 1=user

// Device (uncached, direct) physical pages: the VGA window A0000-BFFFF and
// the 4 MB SVGA linear framebuffer at 0F800000 (248 MB, where ao486 exposes
// its DDR3 framebuffer and UniVBE finds the ET4000/W32 linear aperture).
function automatic logic is_device_page(input logic [19:0] pfn);
    is_device_page = (pfn[19:5] == 15'h5) || (pfn[19:10] == 10'h03E);
endfunction

endpackage
