//! Internal finite element result storage for the native design product.
use super::*;
use crate::persist::{Reader, Writer, corrupt};

fn data(w: &mut Writer, bytes: &[u8]) {
    w.u64(bytes.len() as u64);
    w.bytes(bytes);
}
fn payload<'a>(r: &mut Reader<'a>) -> Result<&'a [u8], SimError> {
    let len = usize::try_from(r.u64()?).map_err(|_| corrupt("result size overflow"))?;
    r.take(len)
}

impl MeshDb {
    pub(crate) fn write_product(&self, w: &mut Writer) -> Result<(), SimError> {
        let BlobStore::Internal { stream, index } = &self.blobs else {
            return Err(corrupt("document results require embedded fragments"));
        };
        w.u32(self.version);
        w.opt_str(self.content_revision.as_deref());
        w.bytes(&self.entity_bytes);
        w.u64(self.revision_id);
        data(w, &self.results_descriptor);
        data(w, &self.element_dimensions);
        for value in [
            &self.solver_data_summary,
            &self.solver_data_mesh_details,
            &self.solver_output,
        ] {
            w.boolean(value.is_some());
            if let Some(value) = value {
                data(w, value);
            }
        }
        for next in [
            self.next_domain_id,
            self.next_domain_point_id,
            self.next_sample_point_id,
            self.next_mesh_id,
            self.next_mesh_fragment_id,
            self.next_field_id,
            self.next_values_fragment_id,
        ] {
            w.u32(next);
        }
        w.u32(self.domains.len() as u32);
        for v in &self.domains {
            w.u32(v.id);
        }
        w.u32(self.domain_points.len() as u32);
        for v in &self.domain_points {
            w.u32(v.id);
            w.u32(v.domain_id);
            w.vec3(v.position);
        }
        w.u32(self.sample_points.len() as u32);
        for v in &self.sample_points {
            w.u32(v.id);
            w.vec3(v.position);
        }
        w.u32(self.meshes.len() as u32);
        for v in &self.meshes {
            w.u32(v.id);
        }
        w.u32(self.mesh_fragments.len() as u32);
        for v in &self.mesh_fragments {
            w.u32(v.id);
        }
        w.u32(self.values_fragments.len() as u32);
        for v in &self.values_fragments {
            w.u32(v.id);
        }
        w.u32(self.fields.len() as u32);
        for field in &self.fields {
            w.u32(field.id);
            w.str(&field.name);
            let (tag, n) = match &field.values {
                FieldValues::Scalar(v) => (0, v.len()),
                FieldValues::Vector(v) => (1, v.len()),
                FieldValues::Tensor2(v) => (2, v.len()),
                FieldValues::Displacement(v) => (3, v.len()),
            };
            w.u32(tag);
            w.u32(n as u32);
            match &field.values {
                FieldValues::Scalar(v) => {
                    for &x in v {
                        w.f64(x);
                    }
                }
                FieldValues::Vector(v) | FieldValues::Displacement(v) => {
                    for &x in v {
                        w.vec3(x);
                    }
                }
                FieldValues::Tensor2(v) => {
                    for &x in v.iter().flatten() {
                        w.f64(x);
                    }
                }
            }
        }
        // Store live blobs only. Superseded versions inside the append-only stream
        // are already part of earlier document revisions.
        w.u32(index.len() as u32);
        let bytes = stream.data.borrow();
        for (name, offset, len) in index {
            w.str(name);
            data(w, &bytes[*offset as usize..(*offset + *len) as usize]);
        }
        Ok(())
    }

    pub(crate) fn read_product(r: &mut Reader<'_>) -> Result<Self, SimError> {
        let mut db = Self::new();
        db.version = r.u32()?;
        db.content_revision = r.opt_str()?;
        db.entity_bytes.copy_from_slice(r.take(16)?);
        db.revision_id = r.u64()?;
        db.results_descriptor = payload(r)?.to_vec();
        db.element_dimensions = payload(r)?.to_vec();
        for target in [
            &mut db.solver_data_summary,
            &mut db.solver_data_mesh_details,
            &mut db.solver_output,
        ] {
            if r.boolean()? {
                *target = Some(payload(r)?.to_vec());
            }
        }
        for next in [
            &mut db.next_domain_id,
            &mut db.next_domain_point_id,
            &mut db.next_sample_point_id,
            &mut db.next_mesh_id,
            &mut db.next_mesh_fragment_id,
            &mut db.next_field_id,
            &mut db.next_values_fragment_id,
        ] {
            *next = r.u32()?;
            if *next == 0 {
                return Err(corrupt("invalid next result id"));
            }
        }
        let id = |reader: &mut Reader<'_>, next: u32| {
            let n = reader.u32()?;
            if n == 0 || n >= next {
                return Err(corrupt("invalid result id"));
            }
            Ok(n)
        };
        for _ in 0..r.u32()? {
            db.domains.push(Domain {
                id: id(r, db.next_domain_id)?,
            });
        }
        for _ in 0..r.u32()? {
            db.domain_points.push(DomainPoint {
                id: id(r, db.next_domain_point_id)?,
                domain_id: r.u32()?,
                position: r.vec3()?,
            });
        }
        for _ in 0..r.u32()? {
            db.sample_points.push(SamplePoint {
                id: id(r, db.next_sample_point_id)?,
                position: r.vec3()?,
            });
        }
        for _ in 0..r.u32()? {
            db.meshes.push(Mesh {
                id: id(r, db.next_mesh_id)?,
            });
        }
        for _ in 0..r.u32()? {
            db.mesh_fragments.push(MeshFragment {
                id: id(r, db.next_mesh_fragment_id)?,
            });
        }
        for _ in 0..r.u32()? {
            db.values_fragments.push(ValuesFragment {
                id: id(r, db.next_values_fragment_id)?,
            });
        }
        for _ in 0..r.u32()? {
            let id = id(r, db.next_field_id)?;
            let name = r.str()?;
            let tag = r.u32()?;
            let n = r.u32()?;
            let (kind, values) = match tag {
                0 => (
                    FieldKind::Scalar,
                    FieldValues::Scalar((0..n).map(|_| r.f64()).collect::<Result<_, _>>()?),
                ),
                1 | 3 => {
                    let values = (0..n).map(|_| r.vec3()).collect::<Result<_, _>>()?;
                    if tag == 1 {
                        (FieldKind::Vector, FieldValues::Vector(values))
                    } else {
                        (FieldKind::Displacement, FieldValues::Displacement(values))
                    }
                }
                2 => {
                    let mut tensors = Vec::new();
                    for _ in 0..n {
                        let mut t = [0.; 6];
                        for x in &mut t {
                            *x = r.f64()?;
                        }
                        tensors.push(t);
                    }
                    (FieldKind::Tensor2, FieldValues::Tensor2(tensors))
                }
                _ => return Err(corrupt("unknown result field kind")),
            };
            db.fields.push(Field {
                id,
                kind,
                name,
                values,
            });
        }
        for _ in 0..r.u32()? {
            let name = r.str()?;
            db.blobs
                .write_blob(&name, payload(r)?)
                .map_err(|_| corrupt("bad result fragment"))?;
        }
        Ok(db)
    }
}
