//! The link model behind behavior's link queries (contracts §16.3).
//!
//! [`LinkModel`] answers [`LinkQuery`] with the renderer's own geometry: light time in
//! ECI solved forward from the emission instant ([`light_time::solve_emit`]), between
//! the two antennas' phase centres ([`Mounted`], with the transmitter in a
//! [`Lookback`] as in the scene builder), and the path's complex antenna gain
//! ([`LinkAntennas::evaluate`]: patterns, polarization, airframe blockage). The
//! received power is `P_t · (λ/(4π·R))² · |c|²`, the power form of the amplitude the
//! renderer fits (contracts §15.4). A path between two isotropic platform origins
//! without airframes has gain exactly 1, as in the scene builder.

use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex};

use iqsim_antenna::link::{Installation, LinkAntennas};
use iqsim_behavior::{AntennaId, LinkQuery, LinkReport, LinkRequest};
use iqsim_core::{AcqInstant, TruthTime};
use iqsim_geo::trajectory::Lookback;
use iqsim_geo::{AltitudeModel, MAX_LOOKBACK, Mounted, SPEED_OF_LIGHT_M_S, Trajectory, light_time};

use crate::antenna::MountPlan;

struct End {
    name: String,
    /// Platform origin.
    platform: Arc<dyn Trajectory>,
    /// Phase centre.
    mounted: Arc<dyn Trajectory>,
    /// Look-back wrappers for the transmit side.
    platform_tx: Arc<dyn Trajectory>,
    mounted_tx: Arc<dyn Trajectory>,
    mount: MountPlan,
}

/// Registered antennas and their installations.
#[derive(Default)]
pub struct LinkModel {
    ends: Vec<End>,
    /// Installations built so far, by (antenna, carrier µHz).
    installs: Mutex<BTreeMap<(u32, i64), Installation>>,
    /// The run's altitude model (Mode C), if set.
    altitude: Option<AltitudeModel>,
}

impl fmt::Debug for LinkModel {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinkModel")
            .field(
                "antennas",
                &self.ends.iter().map(|e| &e.name).collect::<Vec<_>>(),
            )
            .finish()
    }
}

impl LinkModel {
    /// An empty model.
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers the antenna `mount` on `platform` under a display `name`.
    pub fn add(
        &mut self,
        name: impl Into<String>,
        platform: Arc<dyn Trajectory>,
        mount: MountPlan,
    ) -> Result<AntennaId, iqsim_geo::GeoError> {
        let mounted: Arc<dyn Trajectory> =
            Arc::new(Mounted::new(Arc::clone(&platform), mount.lever_arm_body_m)?);
        let platform_tx: Arc<dyn Trajectory> =
            Arc::new(Lookback::new(Arc::clone(&platform), MAX_LOOKBACK)?);
        let mounted_tx: Arc<dyn Trajectory> =
            Arc::new(Lookback::new(Arc::clone(&mounted), MAX_LOOKBACK)?);
        self.ends.push(End {
            name: name.into(),
            platform,
            mounted,
            platform_tx,
            mounted_tx,
            mount,
        });
        Ok(AntennaId((self.ends.len() - 1) as u32))
    }

    /// Sets the altitude model behind [`LinkQuery::pressure_altitude_ft`].
    pub fn set_altitude(&mut self, model: AltitudeModel) {
        self.altitude = Some(model);
    }

    /// The display name of `antenna`.
    pub fn name(&self, antenna: AntennaId) -> Option<&str> {
        self.ends.get(antenna.0 as usize).map(|e| e.name.as_str())
    }

    fn installation(&self, id: AntennaId, carrier_uhz: i64) -> Result<Installation, String> {
        let mut cache = self
            .installs
            .lock()
            .map_err(|_| "installation cache lock poisoned".to_owned())?;
        if let Some(i) = cache.get(&(id.0, carrier_uhz)) {
            return Ok(i.clone());
        }
        let end = &self.ends[id.0 as usize];
        let inst = end
            .mount
            .installation(carrier_uhz as f64 * 1e-6)
            .map_err(|e| format!("{}: {e}", end.name))?;
        cache.insert((id.0, carrier_uhz), inst.clone());
        Ok(inst)
    }
}

impl LinkQuery for LinkModel {
    fn query(&self, r: &LinkRequest) -> Result<LinkReport, String> {
        let end = |id: AntennaId| {
            self.ends
                .get(id.0 as usize)
                .ok_or_else(|| format!("unknown antenna {}", id.0))
        };
        let (tx, rx) = (end(r.tx)?, end(r.rx)?);
        if r.carrier_uhz <= 0 || !(r.power_w.is_finite() && r.power_w >= 0.0) {
            return Err("the carrier must be positive and the power finite".to_owned());
        }
        // As in the scene builder: two origin mounts use the platform trajectories.
        let plain = tx.mount.is_origin() && rx.mount.is_origin();
        let (rx_traj, tx_traj) = if plain {
            (&rx.platform, &tx.platform_tx)
        } else {
            (&rx.mounted, &tx.mounted_tx)
        };
        let lt = light_time::solve_emit(
            &**rx_traj,
            &**tx_traj,
            AcqInstant::from_truth_time(r.emit_time),
        )
        .map_err(|e| format!("{} → {}: {e}", tx.name, rx.name))?;
        let carrier_hz = r.carrier_uhz as f64 * 1e-6;
        let lambda = SPEED_OF_LIGHT_M_S / carrier_hz;
        let friis = lambda / (4.0 * core::f64::consts::PI * lt.range_m);
        let free_space = friis * friis;
        let (tx_gain, rx_gain, polarization, shadow, tx_blocked, rx_blocked, path) = if plain {
            (1.0, 1.0, 1.0, 1.0, false, false, 1.0)
        } else {
            let antennas = LinkAntennas {
                tx: self.installation(r.tx, r.carrier_uhz)?,
                rx: self.installation(r.rx, r.carrier_uhz)?,
            };
            let g = antennas.evaluate(&lt);
            let factor = |blocked: bool, inst: &Installation| match (&inst.airframe, blocked) {
                (Some(a), true) => a.shadow_factor() * a.shadow_factor(),
                _ => 1.0,
            };
            let shadow =
                factor(g.state.tx_blocked, &antennas.tx) * factor(g.state.rx_blocked, &antennas.rx);
            (
                g.tx_gain,
                g.rx_gain,
                g.polarization,
                shadow,
                g.state.tx_blocked,
                g.state.rx_blocked,
                g.gain.norm_sqr(),
            )
        };
        let tau_ps = libm::ceil(lt.tau_s * 1e12);
        if !(0.0..9.0e18).contains(&tau_ps) {
            return Err(format!("light time {} s is out of range", lt.tau_s));
        }
        let arrival = r
            .emit_time
            .as_ps()
            .checked_add(tau_ps as i64)
            .map(TruthTime::from_ps)
            .ok_or_else(|| "arrival overflows truth time".to_owned())?;
        Ok(LinkReport {
            emit_time: r.emit_time,
            delay_s: lt.tau_s,
            arrival,
            range_m: lt.range_m,
            free_space,
            tx_gain,
            rx_gain,
            polarization,
            shadow,
            tx_blocked,
            rx_blocked,
            received_power_w: r.power_w * free_space * path,
        })
    }

    fn pressure_altitude_ft(&self, antenna: AntennaId, at: TruthTime) -> Result<f64, String> {
        let end = self
            .ends
            .get(antenna.0 as usize)
            .ok_or_else(|| format!("unknown antenna {}", antenna.0))?;
        let model = self
            .altitude
            .as_ref()
            .ok_or_else(|| "no altitude model is set".to_owned())?;
        let state = end
            .platform
            .state_at(at)
            .map_err(|e| format!("{}: {e}", end.name))?;
        let geodetic = state
            .position
            .to_geodetic()
            .map_err(|e| format!("{}: {e}", end.name))?;
        model
            .pressure_altitude_ft(geodetic)
            .map_err(|e| format!("{}: {e}", end.name))
    }
}
