//! Body healing and the sheet-and-solid repair operations: stitch (sewing open bodies
//! within a tolerance into one body, a solid when the result closes), unstitch, untrim,
//! patch, delete face with and without healing, and the body checksum.
//!
//! Every operation here works on copies and never mutates its inputs.

mod extract;
