//! A thin wrapper around MuJoCo: things have names, addresses have types, and a simulation that breaks down says so.

use std::path::Path;

use mujoco_rs::prelude::{MjData, MjModel, MjtJoint, MjtObjBase, MjtWarning};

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
}

impl std::fmt::Debug for World {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("World")
            .field("time", &self.time())
            .finish_non_exhaustive()
    }
}

impl World {
    /// A world as described.
    ///
    /// If masses were changed in the [`Blueprint`], this works out anew what MuJoCo derives from them.
    pub fn new(blueprint: &Blueprint) -> Self {
        let mut data = MjData::new(Box::new(blueprint.0.clone()));
        data.set_const();
        data.reset();
        Self { data }
    }

    /// What MuJoCo itself knows, for everything that is not in here.
    pub fn mujoco(&self) -> &MjData<Box<MjModel>> {
        &self.data
    }

    /// The same, to change it.
    pub fn mujoco_mut(&mut self) -> &mut MjData<Box<MjModel>> {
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

    /// Lets one step of time pass.
    pub fn step(&mut self) -> Result<(), Error> {
        let time = self.time();
        self.data.step();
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
            Err(Error::BrokeDown { time })
        } else {
            Ok(())
        }
    }

    /// Works out places, forces, sensors and contacts for the state as it is now.
    ///
    /// This also changes from where MuJoCo starts to look for the forces of the next step, and with that its last digits. See
    /// [`peek`](Self::peek).
    pub fn refresh(&mut self) {
        self.data.forward();
    }

    /// Like [`refresh`](Self::refresh), and also the accelerations of bodies. It does not change what the next step does.
    pub fn peek(&mut self) {
        let start = self.data.qacc_warmstart().to_vec();
        self.data.forward();
        self.data.qacc_warmstart_mut().copy_from_slice(&start);
        self.data.rne_post_constraint();
    }

    fn find(&self, object: MjtObjBase, kind: &'static str, name: &str) -> Result<usize, Error> {
        self.data
            .model()
            .name_to_id(object, name)
            .ok_or_else(|| Error::Unknown {
                kind,
                name: name.into(),
            })
    }

    /// The body with this name.
    pub fn body(&self, name: &str) -> Result<Body, Error> {
        self.find(MjtObjBase::mjOBJ_BODY, "body", name).map(Body)
    }

    /// The hinge or slide with this name.
    pub fn joint(&self, name: &str) -> Result<Joint, Error> {
        let id = self.find(MjtObjBase::mjOBJ_JOINT, "joint", name)?;
        let model = self.data.model();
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
    }

    /// Gives a joint a speed by hand.
    pub fn set_speed(&mut self, joint: Joint, speed: f64) {
        self.data.qvel_mut()[joint.speed] = speed;
    }

    /// Where a hinge is, in m.
    pub fn anchor(&self, joint: Joint) -> [f64; 3] {
        self.data.xanchor()[joint.id]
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

    /// The force of a muscle or a motor, in N or N·m. Muscles pull, and that is negative.
    pub fn force(&self, actuator: Actuator) -> f64 {
        self.data.actuator_force()[actuator.0]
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
