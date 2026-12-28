//! NC selection, tool ordering and estimates share the document's operation IDs.
use super::*;
use cw_cam::toolpath::time::MachiningTime;

pub(super) const INPUT: &str = "cw::cam::NCProgramInput";
pub(super) const PROGRAM: &str = "cw::cam::NCProgram";
pub(super) const PROGRAMS: &str = "cw::cam::NCPrograms";
const TIME: &str = "cw::cam::MachiningTime";

struct Estimate(MachiningTime);
impl ApiObject for Estimate {
    fn object_type(&self) -> String {
        TIME.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn result(o: &ObjRef) -> BindingResult<&MachiningTime> {
    Ok(&downcast::<Estimate>(o, TIME)?.0)
}
pub(super) fn estimate() -> MemberDef {
    method(
        "getMachiningTime",
        vec![
            Param::new("operations", ParamType::Any),
            Param::new("feedScale", ParamType::Float),
            Param::new("rapidFeed", ParamType::Float),
            Param::new("toolChangeTime", ParamType::Float),
        ],
        "cw.cam.MachiningTime",
        |o, a| {
            on(o, |d, cam, _, _| {
                let objects = items(&a[0])?
                    .iter()
                    .map(|obj| {
                        if let Some(Handle(root, T::Manufacture(I::Program(id)))) =
                            obj.downcast::<Handle>()
                            && *root == d.root_component_key()
                        {
                            Ok(*id)
                        } else {
                            op_id(obj, d.root_component_key())
                        }
                    })
                    .collect::<CamResult<Vec<_>>>()?;
                let t = cam.machining_time(
                    &objects,
                    a[1].as_float(),
                    a[2].as_float(),
                    a[3].as_float(),
                )?;
                Ok(ApiValue::Object(ObjRef::new(Estimate(t))))
            })
        },
    )
}

fn selection(d: &Design, c: &CamDocument, ids: &[ObjectId]) -> CamResult<ApiValue> {
    let mut objects = Vec::with_capacity(ids.len());
    for &id in ids {
        let t = match c.object(id)?.kind {
            ObjectKind::Setup(_) => I::Setup(id),
            ObjectKind::Operation => I::Operation(id),
            _ => return Err(CamError::bad_call("unsupported operation owner")),
        };
        objects.push(item(d, t));
    }
    Ok(ApiValue::List(objects))
}

fn operations() -> MemberDef {
    prop_rw(
        "operations",
        "cw.cam.OperationBase[]",
        |o| {
            if let Some(draft) = o.downcast::<Draft<NcProgramInput>>() {
                return product(draft.0, |d, c, _| {
                    selection(d, c, &draft.1.borrow().operations)
                });
            }
            on(o, |d, c, _, t| {
                selection(d, c, &c.object(t.id().unwrap())?.nc_operations)
            })
        },
        ParamType::Any,
        |o, v| {
            if let Some(draft) = o.downcast::<Draft<NcProgramInput>>() {
                let sources = product(draft.0, |d, c, _| {
                    let sources = ids(d, &v)?;
                    for &id in &sources {
                        c.object(id)?;
                    }
                    Ok(sources)
                })?;
                draft.1.borrow_mut().operations = sources;
                return Ok(());
            }
            on(o, |d, c, _, t| {
                c.set_nc_program_operations(t.id().unwrap(), ids(d, &v)?)
            })
        },
    )
}
fn draft_nc(o: &ObjRef) -> BindingResult<&Draft<NcProgramInput>> {
    downcast(o, INPUT)
}

pub(super) fn install(classes: &mut Vec<ClassDef>) {
    let mut list = collection_class(I::Programs);
    list.members.extend([
        method(
            "itemByOperationId",
            vec![Param::new("id", ParamType::Int)],
            "cw.cam.NCProgram",
            |o, a| {
                on(o, |d, c, _, _| {
                    Ok(c.nc_programs()
                        .iter()
                        .find(|&&id| i64::from(id) == a[0].as_int())
                        .map_or(ApiValue::None, |&id| item(d, I::Program(id))))
                })
            },
        ),
        method("createInput", vec![], "cw.cam.NCProgramInput", |o, _| {
            on(o, |d, c, _, _| Ok(draft(d, c.create_nc_program_input())))
        }),
        method(
            "add",
            vec![Param::new(
                "input",
                ParamType::Object {
                    class_type: INPUT,
                    nullable: false,
                },
            )],
            "cw.cam.NCProgram",
            |o, a| {
                on(o, |d, c, _, _| {
                    Ok(item(d, I::Program(c.add_nc_program(input(&a[0], d)?)?)))
                })
            },
        ),
    ]);
    classes.extend([
        list,
        class(
            INPUT,
            Some(BASE),
            vec![
                params::member(),
                operations(),
                prop_rw(
                    "displayName",
                    "str",
                    |o| Ok(ApiValue::Str(draft_nc(o)?.1.borrow().display_name.clone())),
                    ParamType::Str,
                    |o, v| {
                        draft_nc(o)?.1.borrow_mut().display_name = v.as_str().to_string();
                        Ok(())
                    },
                ),
            ],
        ),
        class(
            PROGRAM,
            Some(BASE_OP),
            vec![
                operations(),
                prop("filteredOperations", "cw.cam.Operation[]", |o| {
                    on(o, |d, c, _, t| {
                        selection(d, c, &c.nc_program_filtered_operations(t.id().unwrap())?)
                    })
                }),
            ],
        ),
        class(
            TIME,
            Some(BASE),
            vec![
                prop("feedDistance", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.feed_distance))
                }),
                prop("rapidDistance", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.rapid_distance))
                }),
                prop("totalFeedTime", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.total_feed_time))
                }),
                prop("totalRapidTime", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.total_rapid_time))
                }),
                prop("toolChangeCount", "int", |o| {
                    Ok(ApiValue::Int(i64::from(result(o)?.tool_change_count)))
                }),
                prop("totalToolChangeTime", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.total_tool_change_time))
                }),
                prop("machiningTime", "float", |o| {
                    Ok(ApiValue::Float(result(o)?.machining_time))
                }),
            ],
        ),
    ]);
}
