//! A thin wrapper around MuJoCo: things have names, addresses have types, and a simulation that breaks down says so.

use std::path::Path;

use mujoco_rs::prelude::{MjData, MjModel, MjtConstraint, MjtJoint, MjtObjBase, MjtWarning};

/// Why something cannot be simulated.
#[derive(Debug, thiserror::Error)]
#[non_exhaustive]
pub enum Error {
    /// MuJoCo does not understand the description of the world. It says why.
    #[error("not a valid world: {0}")]
    World(String),
    /// Nothing of this kind has this name.
    #[error("there is no {kind} with the name {name:?}")]
    Unknown {
        /// What was looked for.
        kind: &'static str,
        /// Its name.
        name: String,
    },
    /// Numbers grew without limit, or something was put in that is no number.
    #[error("the simulation broke down {time} s after its start")]
    BrokeDown {
        /// When that happened, in s since the start.
        time: f64,
    },
    /// Something that was given does not make sense. It says what.
    #[error("{0}")]
    Input(String),
    /// A file cannot be read or written.
    #[error(transparent)]
    File(#[from] std::io::Error),
}

/// The description of a world, from which any number of [`World`]s can be made. That is much faster than reading it again.
#[derive(Clone)]
pub struct Blueprint(MjModel);

impl std::fmt::Debug for Blueprint {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Blueprint")
    }
}

impl Blueprint {
    /// Reads MuJoCo's XML from a file. Meshes are searched next to it.
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, Error> {
        MjModel::from_xml(path)
            .map(Self)
            .map_err(|e| Error::World(e.to_string()))
    }

    /// Reads MuJoCo's XML from a file, and lets `edit` change the text first, for example to put another ground into it. If that fails, so does
    /// this.
    ///
    /// The description has to name the folder of its meshes as `meshdir="meshes"`.
    pub fn from_file_with(
        path: impl AsRef<Path>,
        edit: impl FnOnce(String) -> Result<String, Error>,
    ) -> Result<Self, Error> {
        let path = path.as_ref().canonicalize()?;
        let meshes = path.with_file_name("meshes");
        let text = std::fs::read_to_string(&path)?.replacen(
            r#"meshdir="meshes""#,
            &format!("meshdir=\"{}\"", meshes.display()),
            1,
        );
        Self::from_xml(&edit(text)?)
    }

    /// Reads MuJoCo's XML. Meshes need full paths then.
    pub fn from_xml(xml: &str) -> Result<Self, Error> {
        MjModel::from_xml_string(xml)
            .map(Self)
            .map_err(|e| Error::World(e.to_string()))
    }

    /// What MuJoCo made of it.
    pub fn model(&self) -> &MjModel {
        &self.0
    }

    /// The same, to change numbers in it before a world is made.
    pub fn model_mut(&mut self) -> &mut MjModel {
        &mut self.0
    }

    /// The body with this name.
    pub fn body(&self, name: &str) -> Result<Body, Error> {
        find(&self.0, MjtObjBase::mjOBJ_BODY, "body", name).map(Body)
    }

    /// The hinge or slide with this name.
    pub fn joint(&self, name: &str) -> Result<Joint, Error> {
        find_joint(&self.0, name)
    }

    /// The muscle or motor with this name.
    pub fn actuator(&self, name: &str) -> Result<Actuator, Error> {
        find(&self.0, MjtObjBase::mjOBJ_ACTUATOR, "muscle or motor", name).map(Actuator)
    }
}

/// A body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Body(pub(crate) usize);

/// A joint with one angle or one distance.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Joint {
    pub(crate) id: usize,
    pub(crate) position: usize,
    pub(crate) speed: usize,
}

/// A muscle or a motor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Actuator(pub(crate) usize);

/// A sensor with one number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sensor(pub(crate) usize);

/// A place that is marked on a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Site(pub(crate) usize);

/// Where two things touch.
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    /// The two bodies. The floor belongs to body 0.
    pub bodies: [usize; 2],
    /// Where, in m.
    pub place: [f64; 3],
    /// How hard they push each other apart, in N.
    pub force: f64,
}

/// A simulated world.
///
/// After [`step`](Self::step), angles and speeds of joints are new, and everything that MuJoCo works out from them (places of bodies, forces,
/// sensors, contacts) is still from the start of the step. [`refresh`](Self::refresh) makes all of it new.
pub struct World {
    data: MjData<Box<MjModel>>,
    /// Whether everything that follows from angles and speeds is already worked out for the state as it is now.
    fresh: bool,
    /// The speeds of all joints before and after the last step.
    stepped: Option<[Vec<f64>; 2]>,
    /// Stands in while the friction of a joint changes. Nothing else ever reads it.
    spare: Option<Box<MjModel>>,
}

impl std::fmt::Debug for World {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("World")
            .field("time", &self.time())
            .finish_non_exhaustive()
    }
}

impl From<Blueprint> for World {
    /// Like [`World::new`], without a copy.
    fn from(blueprint: Blueprint) -> Self {
        let mut data = MjData::new(Box::new(blueprint.0));
        data.set_const();
        data.reset();
        Self {
            data,
            fresh: false,
            stepped: None,
            spare: None,
        }
    }
}

fn find(
    model: &MjModel,
    object: MjtObjBase,
    kind: &'static str,
    name: &str,
) -> Result<usize, Error> {
    model
        .name_to_id(object, name)
        .ok_or_else(|| Error::Unknown {
            kind,
            name: name.into(),
        })
}

fn find_joint(model: &MjModel, name: &str) -> Result<Joint, Error> {
    let id = find(model, MjtObjBase::mjOBJ_JOINT, "joint", name)?;
    if !matches!(
        model.jnt_type()[id],
        MjtJoint::mjJNT_HINGE | MjtJoint::mjJNT_SLIDE
    ) {
        return Err(Error::Unknown {
            kind: "hinge or slide",
            name: name.into(),
        });
    }
    Ok(Joint {
        id,
        position: model.jnt_qposadr()[id] as usize,
        speed: model.jnt_dofadr()[id] as usize,
    })
}

impl World {
    /// A world as described.
    ///
    /// If masses were changed in the [`Blueprint`], this works out anew what MuJoCo derives from them.
    pub fn new(blueprint: &Blueprint) -> Self {
        Self::from(blueprint.clone())
    }

    /// The description of this world as it is now, with all numbers that were changed in it.
    pub fn blueprint(&self) -> Blueprint {
        Blueprint(self.data.model().clone())
    }

    /// What MuJoCo itself knows, for everything that is not in here.
    pub fn mujoco(&self) -> &MjData<Box<MjModel>> {
        &self.data
    }

    /// The same, to change it.
    pub fn mujoco_mut(&mut self) -> &mut MjData<Box<MjModel>> {
        self.fresh = false;
        &mut self.data
    }

    /// s since the start.
    pub fn time(&self) -> f64 {
        self.data.time()
    }

    /// How long a step is, in s.
    pub fn time_step(&self) -> f64 {
        self.data.model().opt().timestep
    }

    /// How heavy everything is together, in kg.
    pub fn mass(&self) -> f64 {
        self.data.model().body_mass().iter().sum()
    }

    /// How hard a joint holds against any motion from the next step on, in N or N·m. What does not fit, such as NaN or less than 0, changes nothing.
    ///
    /// The joint needs some friction from the start on for that. If it had none, this only works from the step after the next one on.
    pub fn hold(&mut self, joint: Joint, friction: f64) {
        let now = self.data.model().dof_frictionloss()[joint.speed];
        if !(friction.is_finite() && friction >= 0.0) || friction.to_bits() == now.to_bits() {
            return;
        }
        let spare = match self.spare.take() {
            Some(spare) => spare,
            None => self.data.model_clone(),
        };
        let mut model = self.data.swap_model(spare);
        model.dof_frictionloss_mut()[joint.speed] = friction;
        self.spare = Some(self.data.swap_model(model));
        // MuJoCo has copied it already for the step that comes now.
        let find = |kinds: &[MjtConstraint], ids: &[i32]| {
            kinds.iter().zip(ids).position(|(kind, id)| {
                *kind == MjtConstraint::mjCNSTR_FRICTION_DOF && *id as usize == joint.speed
            })
        };
        if let Some(row) = find(self.data.efc_type(), self.data.efc_id()) {
            self.data.efc_frictionloss_mut()[row] = friction;
        }
        if let Some(row) = find(self.data.iefc_type(), self.data.iefc_id()) {
            self.data.iefc_frictionloss_mut()[row] = friction;
        }
    }

    /// Lets one step of time pass.
    ///
    /// It is faster right after [`refresh`](Self::refresh) or [`peek`](Self::peek), and does the same.
    pub fn step(&mut self) -> Result<(), Error> {
        let time = self.time();
        let before = self.data.qvel().to_vec();
        if std::mem::take(&mut self.fresh) {
            // Places, contacts and speeds of bodies are known. What is missing are forces, and the step itself.
            self.data.step2();
        } else {
            self.data.step();
        }
        // MuJoCo itself would only write a warning to a file, and start over.
        let mut broken = false;
        for kind in [
            MjtWarning::mjWARN_BADQPOS,
            MjtWarning::mjWARN_BADQVEL,
            MjtWarning::mjWARN_BADQACC,
            MjtWarning::mjWARN_BADCTRL,
        ] {
            let warning = &mut self.data.warning_mut()[kind as usize];
            broken |= warning.number > 0;
            warning.number = 0;
        }
        if broken {
            self.stepped = None;
            Err(Error::BrokeDown { time })
        } else {
            self.stepped = Some([before, self.data.qvel().to_vec()]);
            Ok(())
        }
    }

    /// Works out where everything is and how fast, but no forces. The next [`step`](Self::step) goes on from there and does the same as without
    /// this. Muscles of our own need it, because their force depends on how long they are now.
    pub fn look(&mut self) {
        if !self.fresh {
            self.data.step1();
            self.fresh = true;
        }
    }

    /// Works out places, forces, sensors and contacts for the state as it is now.
    ///
    /// This also changes from where MuJoCo starts to look for the forces of the next step, and with that its last digits. See
    /// [`peek`](Self::peek).
    pub fn refresh(&mut self) {
        self.data.forward();
        self.fresh = true;
    }

    /// Like [`refresh`](Self::refresh), and also the accelerations of bodies. It does not change what the next step does.
    ///
    /// The accelerations are how the speeds really changed in the last step. MuJoCo works them out before it damps the joints, and for the light ankle, that
    /// can be several times too much. If there was no step, or somebody has changed the speeds since, they are those of MuJoCo.
    pub fn peek(&mut self) {
        let start = self.data.qacc_warmstart().to_vec();
        self.data.forward();
        self.data.qacc_warmstart_mut().copy_from_slice(&start);
        let seconds = self.time_step();
        if let Some([before, after]) = &self.stepped
            && after == self.data.qvel()
        {
            for (change, (after, before)) in self
                .data
                .qacc_mut()
                .iter_mut()
                .zip(after.iter().zip(before))
            {
                *change = (after - before) / seconds;
            }
        }
        self.data.rne_post_constraint();
        self.fresh = true;
    }

    fn find(&self, object: MjtObjBase, kind: &'static str, name: &str) -> Result<usize, Error> {
        find(self.data.model(), object, kind, name)
    }

    /// The body with this name.
    pub fn body(&self, name: &str) -> Result<Body, Error> {
        self.find(MjtObjBase::mjOBJ_BODY, "body", name).map(Body)
    }

    /// The hinge or slide with this name.
    pub fn joint(&self, name: &str) -> Result<Joint, Error> {
        find_joint(self.data.model(), name)
    }

    /// The muscle or motor with this name.
    pub fn actuator(&self, name: &str) -> Result<Actuator, Error> {
        self.find(MjtObjBase::mjOBJ_ACTUATOR, "muscle or motor", name)
            .map(Actuator)
    }

    /// The sensor with this name.
    pub fn sensor(&self, name: &str) -> Result<Sensor, Error> {
        let id = self.find(MjtObjBase::mjOBJ_SENSOR, "sensor", name)?;
        Ok(Sensor(self.data.model().sensor_adr()[id] as usize))
    }

    /// The marked place with this name.
    pub fn site(&self, name: &str) -> Result<Site, Error> {
        self.find(MjtObjBase::mjOBJ_SITE, "site", name).map(Site)
    }

    /// Puts all joints into a pose that the description has under this name, and gives them the speeds that belong to it.
    pub fn pose(&mut self, name: &str) -> Result<(), Error> {
        let key = self.find(MjtObjBase::mjOBJ_KEY, "pose", name)?;
        let model = self.data.model();
        let (angles, speeds) = (self.data.qpos().len(), self.data.qvel().len());
        let position = model.key_qpos()[key * angles..][..angles].to_vec();
        let speed = model.key_qvel()[key * speeds..][..speeds].to_vec();
        self.data.qpos_mut().copy_from_slice(&position);
        self.data.qvel_mut().copy_from_slice(&speed);
        self.fresh = false;
        Ok(())
    }

    /// How high the lowest corner of a mesh is, in m, for the thing with this name.
    pub fn lowest(&self, name: &str) -> Result<f64, Error> {
        let geom = self.find(MjtObjBase::mjOBJ_GEOM, "mesh", name)?;
        let model = self.data.model();
        let mesh = usize::try_from(model.geom_dataid()[geom]).map_err(|_| Error::Unknown {
            kind: "mesh",
            name: name.into(),
        })?;
        let (first, count) = (model.mesh_vertadr()[mesh], model.mesh_vertnum()[mesh]);
        let turn = self.data.geom_xmat()[geom];
        let lowest = model.mesh_vert()[first as usize..][..count as usize]
            .iter()
            .map(|corner| (0..3).map(|i| turn[6 + i] * f64::from(corner[i])).sum())
            .fold(f64::INFINITY, f64::min);
        Ok(self.data.geom_xpos()[geom][2] + lowest)
    }

    /// Where a marked place is, in m.
    pub fn spot(&self, site: Site) -> [f64; 3] {
        self.data.site_xpos()[site.0]
    }

    /// How fast the center of mass of a body moves, in m/s.
    pub fn velocity(&self, body: Body) -> [f64; 3] {
        let [_, _, _, x, y, z] = self
            .data
            .object_velocity(MjtObjBase::mjOBJ_BODY, body.0, false);
        [x, y, z]
    }

    /// How fast a body turns about the axes of the world, in rad/s.
    pub fn turning(&self, body: Body) -> [f64; 3] {
        let [x, y, z, ..] = self
            .data
            .object_velocity(MjtObjBase::mjOBJ_XBODY, body.0, false);
        [x, y, z]
    }

    /// Where the origin of a body is, in m.
    pub fn place(&self, body: Body) -> [f64; 3] {
        self.data.xpos()[body.0]
    }

    /// How a body is turned, as w, x, y, z.
    pub fn quaternion(&self, body: Body) -> [f64; 4] {
        self.data.xquat()[body.0]
    }

    /// The axes of a body in the world, row by row. The columns are its axes.
    pub fn axes(&self, body: Body) -> [f64; 9] {
        self.data.xmat()[body.0]
    }

    /// How fast a joint's angle or distance is, in rad/s or m/s.
    pub fn speed(&self, joint: Joint) -> f64 {
        self.data.qvel()[joint.speed]
    }

    /// The angle of a hinge in rad, or how far a slide is out in m.
    pub fn position(&self, joint: Joint) -> f64 {
        self.data.qpos()[joint.position]
    }

    /// Puts a joint into a position by hand.
    pub fn set_position(&mut self, joint: Joint, position: f64) {
        self.data.qpos_mut()[joint.position] = position;
        self.fresh = false;
    }

    /// Gives a joint a speed by hand.
    pub fn set_speed(&mut self, joint: Joint, speed: f64) {
        self.data.qvel_mut()[joint.speed] = speed;
        self.fresh = false;
    }

    /// Where a hinge is, in m.
    pub fn anchor(&self, joint: Joint) -> [f64; 3] {
        self.data.xanchor()[joint.id]
    }

    /// Around which line a hinge turns, as a direction in the world. Looking along it, positive is clockwise.
    pub fn axis(&self, joint: Joint) -> [f64; 3] {
        self.data.xaxis()[joint.id]
    }

    /// What all muscles and motors do to a joint, in N·m or N.
    pub fn actuated(&self, joint: Joint) -> f64 {
        self.data.qfrc_actuator()[joint.speed]
    }

    /// Pushes a joint from now on, in N·m or N, on top of its muscles and motors.
    pub fn push(&mut self, joint: Joint, force: f64) {
        self.data.qfrc_applied_mut()[joint.speed] = force;
    }

    /// Tells a muscle or a motor what to do from now on.
    pub fn command(&mut self, actuator: Actuator, value: f64) {
        self.data.ctrl_mut()[actuator.0] = value;
    }

    /// What an actuator was last told with [`command`](Self::command).
    pub fn commanded(&self, actuator: Actuator) -> f64 {
        self.data.ctrl()[actuator.0]
    }

    /// The force of a muscle or a motor, in N or N·m. Muscles pull, and that is negative.
    pub fn force(&self, actuator: Actuator) -> f64 {
        self.data.actuator_force()[actuator.0]
    }

    /// How active a muscle is, from 0 to 1. A motor is always at 0.
    pub fn activation(&self, muscle: Actuator) -> f64 {
        usize::try_from(self.data.model().actuator_actadr()[muscle.0])
            .map_or(0.0, |address| self.data.act()[address])
    }

    /// Makes a muscle this active by hand. This does nothing to a motor.
    pub fn set_activation(&mut self, muscle: Actuator, activation: f64) {
        if let Ok(address) = usize::try_from(self.data.model().actuator_actadr()[muscle.0]) {
            self.data.act_mut()[address] = activation;
            self.fresh = false;
        }
    }

    /// The numbers that say how strong an actuator is. For a motor, the first one is N·m for a command of 1. For a muscle, the third one is
    /// how hard it can pull at most, in N.
    pub(crate) fn gains(&self, actuator: Actuator) -> &[f64] {
        &self.data.model().actuator_gainprm()[actuator.0]
    }

    /// What a sensor reads.
    pub fn read(&self, sensor: Sensor) -> f64 {
        self.data.sensordata()[sensor.0]
    }

    /// Everything that touches. Only right after [`refresh`](Self::refresh) or [`peek`](Self::peek): after a step, contacts and forces do not
    /// belong together, and the forces can be anything.
    pub fn contacts(&self) -> impl Iterator<Item = Contact> + '_ {
        let bodies = self.data.model().geom_bodyid();
        self.data
            .contact()
            .iter()
            .enumerate()
            .map(move |(i, contact)| Contact {
                bodies: contact
                    .geom
                    .map(|geom| usize::try_from(geom).map_or(0, |geom| bodies[geom] as usize)),
                place: contact.pos,
                force: self.data.contact_force(i)[0],
            })
    }
}
