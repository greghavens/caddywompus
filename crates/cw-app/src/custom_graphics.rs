//! Display-only geometry supplied by clients, scoped to an open document.

use cw_design::types::ComponentKey;
use cw_math::{Matrix4,Point3,Vector3,eval::CurveEvaluator};
use cw_render::graphics::{ColorEffect,CustomGraphicsCoordinates,CustomGraphicsGroups,Drawable,EntityAttributes};
use cw_render::enums::{CullMode,BillBoardStyle,LineStylePattern};
use eframe::egui::{self,Color32,Pos2,Stroke};
use crate::camera::{Camera,CameraType};
use crate::documents::OpenDocument;
use crate::viewport::{self,ViewRect};

impl OpenDocument {
    /// Transient graphics for this component, shared by its visible occurrences.
    pub fn custom_graphics(&mut self,component:ComponentKey)->cw_render::ApiResult<&mut CustomGraphicsGroups>{
        self.design().component_name(component).map_err(|e|cw_render::ApiError::bad_call(e.to_string()))?;
        Ok(self.graphics.entry(component).or_insert_with(||CustomGraphicsGroups::new(None)))
    }

    pub(crate) fn paint_graphics(&self,painter:&egui::Painter,camera:&Camera,rect:ViewRect,origin:Pos2,base:Color32) {
        if self.graphics.is_empty(){return;}
        let view=View {camera,rect,origin,base};
        let mut draw=Vec::new();
        let d=self.design();
        let root=d.root_component_key();
        if let Some(tree)=self.graphics.get(&root){view.collect(tree,Matrix4::IDENTITY,&mut draw);}
        if self.graphics.keys().any(|k|*k!=root) {
            for path in d.component_all_occurrences(root).unwrap_or_default(){
                if let Ok(component)=d.occurrence_component(&path)
                    && let Some(tree)=self.graphics.get(&component)
                    && d.occurrence_is_visible(&path)==Ok(true)
                    && let Ok(t)=d.occurrence_transform2(&path)
                    && let Ok(m)=Matrix4::from_array(&t) {
                    view.collect(tree,m,&mut draw);
                }
            }
        }
        draw.sort_by_key(|item|item.style.priority);
        for item in draw {view.paint(painter,item);}
    }
}

struct View<'a>{
    camera:&'a Camera,
    rect:ViewRect,
    origin:Pos2,
    base:Color32,
}

#[derive(Clone,Copy)]
struct Style<'a>{
    transform:Matrix4,
    effect:Option<&'a ColorEffect>,
    opacity:f64,
    priority:i32,
}

struct Item<'a>{
    style:Style<'a>,
    data:&'a Drawable,
    cull:CullMode,
}

impl View<'_> {
    fn pixel(&self,p:Point3)->f64{
        let size=viewport::pixel_size(self.camera,self.rect);
        if self.camera.camera_type==CameraType::Orthographic{return size;}
        let depth=(self.camera.eye-p).dot(self.camera.eye_direction());
        size*depth/self.camera.distance()
    }

    fn transform(&self,parent:Matrix4,a:&EntityAttributes)->Matrix4{
        let mut m=parent*a.transform;
        let (right,up,back)=self.camera.basis();
        if let Some(board)=a.billboard {
            let (o,x,y,z)=m.get_as_coordinate_system();
            let (u,v,w)=match board.style {
                BillBoardStyle::Screen=>(right,up,back),
                BillBoardStyle::Axial=>{
                    let axis=board.effective_axis(right).try_normalized().unwrap_or(right);
                    let normal=(back-axis*axis.dot(back)).try_normalized().unwrap_or_else(||axis.arbitrary_perpendicular());
                    (axis,normal.cross(axis),normal)
                }
                BillBoardStyle::RightReading=>{
                    let sign=if x.dot(right)<0. {-1.}else{1.};
                    (x.normalized()*sign,y.normalized(),z.normalized()*sign)
                }
            };
            m=Matrix4::from_coordinate_system(o,u*x.length(),v*y.length(),w*z.length());
        }
        if let Some(scale)=a.view_scale {
            let anchor=m*scale.anchor_point();
            let k=self.pixel(anchor)*scale.pixel_scale();
            let (o,x,y,z)=m.get_as_coordinate_system();
            m=Matrix4::from_coordinate_system(anchor+(o-anchor)*k,x*k,y*k,z*k);
        }
        if let Some(place)=a.view_placement {
            let anchor=m*place.anchor_point();
            let pos=place.screen_position(self.rect.width,self.rect.height);
            if let Some([x,y])=viewport::project(self.camera,self.rect,anchor){
                let delta=(right*(pos.x-x)+up*(y-pos.y))*self.pixel(anchor);
                m=Matrix4::from_translation(delta)*m;
            }
        }
        m
    }

    fn collect<'a>(&self,tree:&'a CustomGraphicsGroups,transform:Matrix4,out:&mut Vec<Item<'a>>) {
        let root=Style{transform,effect:None,opacity:1.,priority:0};
        let mut stack:Vec<_>=(0..tree.count()).rev().filter_map(|i|tree.item(i as i32).ok().map(|id|(id,root))).collect();
        while let Some((id,parent))=stack.pop(){
            let (Ok(a),Ok(data))=(tree.attributes(id),tree.drawable(id)) else {continue;};
            if !a.visible {continue;}
            let (alpha,replace)=a.opacity();
            let style=Style{
                transform:self.transform(parent.transform,a),
                effect:a.color().or(parent.effect),
                opacity:if replace {alpha}else{parent.opacity*alpha},
                priority:parent.priority.saturating_add(a.depth_priority)
            };
            if let Drawable::Group{children,..}=data {
                stack.extend(children.iter().rev().map(|&child|(child,style)));
            }else{
                out.push(Item{style,data,cull:a.cull_mode});
            }
        }
    }

    fn project(&self,m:Matrix4,p:Point3)->Option<Pos2> {
        let [x,y]=viewport::project(self.camera,self.rect,m*p)?;
        let position=self.origin+egui::vec2(x as f32,y as f32);
        position.is_finite().then_some(position)
    }
}
