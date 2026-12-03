// SPDX-License-Identifier: Apache-2.0
//! `estimate_parasitics -placement` — `EstimateParasitics::estimateWireParasitics` and the calls
//! under it, one function per reference function, in its order:
//!
//! [`estimate_wire_parasitics`] (every `dbNet`, block order) → [`estimate_wire_parasitic`] (the
//! net's first driver) → [`estimate_wire_parasitic_drvr`] (power / ground / special / pad) →
//! [`estimate_wire_parasitic_steiner`] (`isSkipPin`, then [`make_steiner_tree`]).
//!
//! This stage decides WHICH nets get a network and builds each one's Steiner tree; the network
//! itself (branches to resistors and capacitors, pin connection) is [`crate::network`].
//!
//! Every decision can also be written as one `VYGE|…` line ([`trace`]), a format a reference run
//! instrumented to print the same fields can be compared against line for line.

#![cfg(feature = "odb")]

use std::collections::BTreeSet;
use vyges_opendb::Db;

use crate::liberty::LibertyClocks;

/// One point of a Steiner tree as `stt::Branch` holds it: a location and the index of the point it
/// connects to (itself for the root).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Branch {
    pub x: i32,
    pub y: i32,
    pub n: usize,
}

/// `stt::Tree`: the first `deg` branches are the input points, the rest Steiner points.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SttTree {
    pub deg: usize,
    pub branch: Vec<Branch>,
}

/// `SteinerTreeBuilder::makeSteinerTree(x, y, drvr_index, alpha)` — injected, so this crate does
/// not carry the FLUTE tables.
pub type SteinerBuilder<'a> = &'a dyn Fn(&[i32], &[i32], usize, f32) -> SttTree;

/// What the timer knows that estimation reads.
pub struct Timing<'a> {
    /// The libraries, when any were read: pin directions and the clock network's arcs.
    pub liberty: Option<&'a LibertyClocks>,
    /// Every `create_clock`'s source ports.
    pub clock_sources: Vec<String>,
    /// `set_propagated_clock` on the clocks: a clock pin is then NOT ideal.
    pub propagated: bool,
}

/// One connected pin, as `connectedPins` / `dbNetwork::location` see it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PinLoc {
    /// `pathName`: `inst/term` or the port's name.
    pub name: String,
    pub is_port: bool,
    pub x: i32,
    pub y: i32,
    pub placed: bool,
}

/// `est::SteinerTree` as the network stage reads it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SteinerTree {
    /// The net's pins in the (x, y) sort — the order `stt` received them.
    pub pinlocs: Vec<PinLoc>,
    pub tree: SttTree,
    /// `drvr_steiner_pt_`: the first branch at the driver's location, or `None` (`kNullPt`).
    pub drvr_pt: Option<usize>,
}

/// What became of one net.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Decision {
    /// `drivers(net)` is empty: no call at all.
    NoDriver,
    Power,
    Ground,
    Special,
    /// `isPadNet`: a port straight to a pad — `makePadParasitic` (a 1 mΩ link, no capacitance)
    /// between the net's first two connected pins.
    Pad { pins: Vec<PinLoc> },
    /// `isSkipPin(driver)`: an ideal clock.
    Skip,
    /// `makeSteinerTree` returned null: fewer than two pins, or one not placed. The pins as sorted.
    NoTree { pinlocs: Vec<PinLoc>, drvr_idx: Option<usize> },
    Tree { tree: SteinerTree, drvr_idx: Option<usize>, non_leaf_clock: bool },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct NetEstimate {
    pub net: String,
    pub drivers: usize,
    pub drvr: Option<String>,
    pub decision: Decision,
}

type Res<T> = Result<T, String>;

/// `PinIdLess`: `dbNetwork::id(pin)` — an instance terminal's odb id × 2, a block terminal's × 2 + 1.
pub fn pin_key(db: &Db, pin: &PinLoc) -> Res<u64> {
    if pin.is_port {
        Ok((u64::from(db.bterm_id(&pin.name).map_err(|e| e.to_string())?) << 1) | 1)
    } else {
        let (inst, term) = pin.name.rsplit_once('/').unwrap_or((&pin.name, ""));
        Ok(u64::from(db.iterm_id(inst, term).map_err(|e| e.to_string())?) << 1)
    }
}

/// The flat pins of a net in the database's order (instance terminals, then ports), each with
/// its [`pin_key`]. ⭐ The instance pins in one read for the net (`net_iterm_places`): by pin,
/// their place, placed flag and id cost two lookups by name each.
fn connected_pins_keyed(db: &Db, net: &str) -> Res<Vec<(u64, PinLoc)>> {
    let mut out = Vec::new();
    let names = db.net_iterms(net);
    let places = db.net_iterm_places(net);
    if places.len() != names.len() {
        return Err(format!("{net}: {} instance pins, {} places", names.len(), places.len()));
    }
    for (it, p) in names.into_iter().zip(places) {
        // dbNetwork::location: the terminal's average XY, else the instance's origin.
        out.push((u64::from(p.id) << 1, PinLoc { name: it, is_port: false, x: p.x, y: p.y, placed: p.placed }));
    }
    for bt in db.net_bterms(net) {
        // A port with no placed pin reads (0, 0).
        let (x, y) = db.bterm_first_pin_location(&bt).unwrap_or((0, 0));
        let status = db.bterm_get_first_pin_placement_status(&bt);
        let pin = PinLoc { name: bt.clone(), is_port: true, x, y, placed: matches!(status.as_str(), "PLACED" | "FIRM" | "LOCKED" | "COVER") };
        out.push((pin_key(db, &pin)?, pin));
    }
    Ok(out)
}

/// The flat pins of a net in `connectedPinIterator` order — ⛔ a `PinSet`, so by `PinIdLess`
/// ([`pin_key`]), not the database's instance-terminals-then-ports order. It decides `net2Pins`
/// (the pad test and the pad resistor's direction) and the pins' order before `makeSteinerTree`'s
/// (x, y) sort, hence ties at one location. (`getFirstDriverTerm` walks the database's own lists.)
fn connected_pins_by_id(db: &Db, net: &str) -> Res<Vec<PinLoc>> {
    Ok(by_id(connected_pins_keyed(db, net)?))
}

/// Keyed pins in `PinSet` order ([`connected_pins_by_id`]).
fn by_id(mut keyed: Vec<(u64, PinLoc)>) -> Vec<PinLoc> {
    keyed.sort_by_key(|(k, _)| *k);
    keyed.into_iter().map(|(_, p)| p).collect()
}

/// `dbNetwork::drivers(net)` — ⛔ NOT OpenSTA's visitor over every driver: `dbNetwork` overrides it
/// with odb's `dbNet::getFirstDriverTerm`, so a net has AT MOST ONE driver here (`report_net`,
/// which walks the generic visitor, can list two — `make_parasitics4`'s `in1`: the input port and a
/// bidirect pad pin — while `est` sees only one: the pad pin at `4155ac31`, the port from `f11b4276`).
///
/// `getFirstDriverTerm`: none on a supply net; else the first BLOCK terminal (net order) that is not
/// supply and is INPUT or INOUT; else the first instance terminal, not supply, not clocked
/// (`isClocked`: a CLOCK master terminal or the terminal's flag) and whose LEF IO type is OUTPUT or
/// INOUT. The LEF types, not liberty's. The walk itself is [`first_driver_of`].
///
/// ⚠️ The `isClocked` exclusion is UNWITNESSED: dropping it changes no corpus case — no net there
/// has a clocked terminal that is also an output or inout.
fn first_driver_term<'a>(db: &Db, net: &str, pins: &'a [PinLoc]) -> Option<&'a PinLoc> {
    let supply = |s: &str| s == "POWER" || s == "GROUND";
    if supply(&db.net_sigtype(net)) {
        return None;
    }
    first_driver_of(
        pins,
        |p| !supply(&db.bterm_get_sig_type(&p.name)) && matches!(db.bterm_get_io_type(&p.name).as_str(), "INPUT" | "INOUT"),
        |p| {
            let (inst, term) = p.name.rsplit_once('/').unwrap_or((&p.name, ""));
            !supply(&db.iterm_get_sig_type(inst, term))
                && !db.iterm_is_clocked(inst, term)
                && matches!(db.iterm_get_io_type(inst, term).as_str(), "OUTPUT" | "INOUT")
        },
    )
}

/// The order `dbNet::getFirstDriverTerm` walks a (non-supply) net's terminals: every block terminal
/// first, then every instance terminal, each in the database's list order; the first one its
/// predicate accepts is the driver.
///
/// 🔑 Block terminals FIRST since the `f11b4276` pin (odb `2a3442396f`, 2026-10-22, a speed-up for
/// high-fanout nets); at `4155ac31` and before, instance terminals came first. A net with BOTH an
/// accepted port and an accepted instance terminal (an input port beside a bidirect pad pin)
/// changes driver with the pin.
fn first_driver_of(pins: &[PinLoc], bterm_drives: impl Fn(&PinLoc) -> bool, iterm_drives: impl Fn(&PinLoc) -> bool) -> Option<&PinLoc> {
    let bterm = pins.iter().filter(|p| p.is_port).find(|p| bterm_drives(p));
    bterm.or_else(|| pins.iter().filter(|p| !p.is_port).find(|p| iterm_drives(p)))
}

/// `isPadNet`: the net's FIRST TWO connected pins (`net2Pins`) are a top-level port and a pad pin —
/// an instance of a PAD-class or COVER_BUMP master (`isPad`), in either order. Only those two are
/// read, whatever else the net connects.
fn is_pad_net(db: &Db, pins: &[PinLoc]) -> Res<bool> {
    let [p1, p2, ..] = pins else { return Ok(false) };
    let is_pad_pin = |p: &PinLoc| -> Res<bool> {
        if p.is_port {
            return Ok(false);
        }
        let inst = p.name.rsplit_once('/').map_or(p.name.as_str(), |(i, _)| i);
        let ty = db.master_get_type(&db.inst_get_master(inst)).map_err(|e| e.to_string())?;
        Ok(ty.starts_with("PAD") || ty == "COVER_BUMP" || ty == "COVER BUMP")
    };
    Ok((p1.is_port && is_pad_pin(p2)?) || (p2.is_port && is_pad_pin(p1)?))
}

/// `estimateWireParasitics`: every `dbNet` in block order. A constant driver (`isConstant`, the
/// logic simulation in `crate::sim`) gets no network; SDC constants are refused before estimation.
pub fn estimate_wire_parasitics(db: &Db, timing: &Timing<'_>, alpha: f32, stt: SteinerBuilder<'_>) -> Res<Vec<NetEstimate>> {
    estimate_wire_parasitics_with_skips(db, timing, &skips(db, timing)?, alpha, stt)
}

/// [`estimate_wire_parasitics`] with the clock nets and constant pins the caller holds; they must
/// describe the design as it is now.
///
/// 🔑 Two stages, in the reference's order: every net's first driver is found in one pass over
/// the block BEFORE any net is estimated (the reference builds its work list ahead of its threads),
/// then each net with a driver is estimated in that list's order.
pub fn estimate_wire_parasitics_with_skips(db: &Db, timing: &Timing<'_>, skips: &Skips, alpha: f32, stt: SteinerBuilder<'_>) -> Res<Vec<NetEstimate>> {
    let work = find_work(db)?;
    work.into_iter().map(|w| estimate_work(db, timing, skips, w, alpha, stt)).collect()
}

/// One net of the work list: its first driver (`None` without one) and its pins by id.
struct Work {
    net: String,
    drvr: Option<PinLoc>,
    pins: Vec<PinLoc>,
}

/// The work list, every `dbNet` in block order with its first driver.
fn find_work(db: &Db) -> Res<Vec<Work>> {
    db.net_names().into_iter().map(|net| {
        // getFirstDriverTerm walks the database's lists: block terminals, then instance terminals.
        let keyed = connected_pins_keyed(db, &net)?;
        let db_order: Vec<PinLoc> = keyed.iter().map(|(_, p)| p.clone()).collect();
        let drvr = first_driver_term(db, &net, &db_order).cloned();
        Ok(Work { net, drvr, pins: by_id(keyed) })
    }).collect()
}

/// `estimateWireParasitic(drvr, net)` for one work-list entry; a net with no driver gets nothing.
fn estimate_work(db: &Db, timing: &Timing<'_>, skips: &Skips, w: Work, alpha: f32, stt: SteinerBuilder<'_>) -> Res<NetEstimate> {
    let Some(drvr) = w.drvr else {
        return Ok(NetEstimate { net: w.net, drivers: 0, drvr: None, decision: Decision::NoDriver });
    };
    let decision = estimate_wire_parasitic_drvr(db, timing, skips, &w.net, &drvr, &w.pins, alpha, stt)?;
    Ok(NetEstimate { net: w.net, drivers: 1, drvr: Some(drvr.name.clone()), decision })
}

/// What `isSkipPin` reads: the nets `findClkNets` reaches from the clock sources (none without a
/// library or a clock), and the pins the logic simulation holds constant (`Sim::isConstant`).
///
/// Both are whole-design walks. A caller estimating one net at a time across many edits (a repair
/// loop) can hold them with [`skips`] and [`estimate_net_with_skips`], and must compute them again
/// after any edit that could change them: one that touches a clock net or a net with a constant pin.
#[derive(Debug, Clone, Default)]
pub struct Skips {
    clock_nets: BTreeSet<String>,
    /// The nets of the ideal clock pins: the ones `isSkipPin` skips.
    ideal_clock_nets: BTreeSet<String>,
    constants: BTreeSet<String>,
}

impl Skips {
    /// The nets on the clock network.
    pub fn clock_nets(&self) -> &BTreeSet<String> {
        &self.clock_nets
    }
    /// The nets on the IDEAL clock network: those an estimate skips.
    pub fn ideal_clock_nets(&self) -> &BTreeSet<String> {
        &self.ideal_clock_nets
    }
    /// The pins (`inst/pin` or a port) the logic simulation holds constant.
    pub fn constant_pins(&self) -> &BTreeSet<String> {
        &self.constants
    }
}

/// The clock nets and the constant pins of the design as it is now (see [`Skips`]).
pub fn skips(db: &Db, timing: &Timing<'_>) -> Res<Skips> {
    let empty = crate::liberty::LibertyClocks::default();
    let values = crate::sim::constant_pins(db, timing.liberty.unwrap_or(&empty)).map_err(|e| e.to_string())?;
    skips_with_constants(db, timing, &values)
}

/// [`skips`] from the constant pins the caller already holds (`crate::sim::constant_pins` on the
/// design as it is now, with the same library): the logic simulation is not run again.
pub fn skips_with_constants(db: &Db, timing: &Timing<'_>, values: &std::collections::BTreeMap<crate::sim::Pin, bool>) -> Res<Skips> {
    let clock_nets = clock_nets_now(db, timing)?;
    // STAGE DUMP — every constant pin and its value, to diff against the reference's
    // `sta::pin_sim_logic_value` over the same design.
    if let Some(path) = std::env::var_os("EST_SIM_DUMP") {
        let mut lines: Vec<String> = values.iter().map(|(p, v)| format!("{} {}", p.path_name(), u8::from(*v))).collect();
        lines.sort();
        std::fs::write(path, lines.join("\n") + "\n").map_err(|e| e.to_string())?;
    }
    let constants = values.keys().map(|p| p.path_name()).collect();
    Ok(Skips::from_parts(clock_nets, constants, timing))
}

/// The clock network's nets on the design as it is now (`ClkNetwork::findClkPins` from the
/// clock sources), none without a library or a clock.
fn clock_nets_now(db: &Db, timing: &Timing<'_>) -> Res<BTreeSet<String>> {
    Ok(match timing.liberty {
        Some(lib) if !timing.clock_sources.is_empty() => crate::clk_network::find_clk_nets(db, lib, &timing.clock_sources).map_err(|e| e.to_string())?,
        _ => BTreeSet::new(),
    })
}

impl Skips {
    fn from_parts(clock_nets: BTreeSet<String>, constants: BTreeSet<String>, timing: &Timing<'_>) -> Skips {
        // One flag for every clock: all of them ideal, or none.
        let ideal_clock_nets = if timing.propagated { BTreeSet::new() } else { clock_nets.clone() };
        Skips { clock_nets, ideal_clock_nets, constants }
    }

    /// These skips after an edit that changed the clock network but no pin's logic value: the
    /// same constant pins, the clock network walked again on the design as it is now — what
    /// [`skips_with_constants`] gives from the same constants, without the logic simulation.
    /// For skips made by [`skips`] / [`skips_with_constants`] (one propagation flag for every clock).
    ///
    /// Rule (OpenSTA: a netlist edit invalidates `ClkNetwork`, which `findClkPins` rebuilds from
    /// the clock sources; `Sim` re-evaluates only the instances whose input values changed, so an
    /// edit that keeps every pin's value — a buffer inserted on, or removed from, a non-constant
    /// net — leaves the constants as they were).
    pub fn with_clock_network_now(self, db: &Db, timing: &Timing<'_>) -> Res<Skips> {
        Ok(Skips::from_parts(clock_nets_now(db, timing)?, self.constants, timing))
    }

    /// These skips' clock network (walked on the same design) with the constant pins of another
    /// simulation of it: what [`skips_with_constants`] gives from `values`, without the clock walk.
    /// For a caller that holds both simulations of one design state — the design's own constants
    /// and those under the SDC's constraint values — and one walk.
    pub fn with_constants(&self, values: &std::collections::BTreeMap<crate::sim::Pin, bool>, timing: &Timing<'_>) -> Skips {
        Skips::from_parts(self.clock_nets.clone(), values.keys().map(|p| p.path_name()).collect(), timing)
    }
}

/// [`skips`] with the clocks' propagation taken per clock and per pin, as the SDC left it.
pub fn skips_with_clocks(db: &Db, timing: &Timing<'_>, clocks: &Clocks) -> Res<Skips> {
    let empty = crate::liberty::LibertyClocks::default();
    let values = crate::sim::constant_pins(db, timing.liberty.unwrap_or(&empty)).map_err(|e| e.to_string())?;
    skips_with_clocks_and_constants(db, timing, clocks, &values)
}

/// [`skips_with_clocks`] from the constant pins the caller already holds — those of a logic
/// simulation under the SDC's `set_case_analysis` / `set_logic_*` ([`crate::sim::constant_pins_constrained`]),
/// which `isSkipPin` asks through `Sta::isConstant` like a tie cell's.
pub fn skips_with_clocks_and_constants(db: &Db, timing: &Timing<'_>, clocks: &Clocks, values: &std::collections::BTreeMap<crate::sim::Pin, bool>) -> Res<Skips> {
    let mut s = skips_with_constants(db, timing, values)?;
    s.ideal_clock_nets = match timing.liberty {
        Some(lib) if !timing.clock_sources.is_empty() => {
            crate::clk_network::find_ideal_clk_nets(db, lib, &timing.clock_sources, &clocks.ideal_sources(), &clocks.propagated_pins).map_err(|e| e.to_string())?
        }
        _ => BTreeSet::new(),
    };
    Ok(s)
}

/// One `create_clock`: its name, its source ports, and whether it is propagated.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ClockDef {
    pub name: String,
    pub sources: Vec<String>,
    pub propagated: bool,
}

/// The SDC clock state the clock network is built from, changed command by command in the order
/// the script ran them.
///
/// 🔑 Reference rule (OpenSTA at the 4155ac3 pin): a fresh clock is ideal (the default of
/// `propagate_all_clocks`) and a named redefinition keeps its propagation; `set_propagated_clock`
/// propagates the clocks or pins it names; `set_clock_latency` without `-source` makes the clock or
/// pins it names ideal again (with `-source` it is an insertion delay and changes nothing here).
/// ⚠️ The latency does NOT invalidate a clock network already built: the next read of it is stale
/// until a clock is made or a propagation set. [`Clocks::set_clock_latency`] refuses that case.
#[derive(Debug, Clone, Default)]
pub struct Clocks {
    clocks: Vec<ClockDef>,
    propagated_pins: BTreeSet<String>,
    /// The clock network was built and nothing has invalidated it since.
    network_built: bool,
}

/// What a clock command names: a clock, or a pin (a port's name, or `inst/term`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ClockObject {
    Clock(String),
    Pin(String),
}

impl Clocks {
    /// The clocks, in definition order.
    pub fn clocks(&self) -> &[ClockDef] {
        &self.clocks
    }
    /// Every clock's source ports.
    pub fn sources(&self) -> Vec<String> {
        self.clocks.iter().flat_map(|c| c.sources.iter().cloned()).collect()
    }
    /// The sources of the clocks that are not propagated.
    pub fn ideal_sources(&self) -> Vec<String> {
        self.clocks.iter().filter(|c| !c.propagated).flat_map(|c| c.sources.iter().cloned()).collect()
    }
    /// True when every clock is propagated (and there is one).
    pub fn all_propagated(&self) -> bool {
        !self.clocks.is_empty() && self.clocks.iter().all(|c| c.propagated)
    }
    /// `create_clock -name name sources`: a fresh clock is ideal; a redefinition keeps propagation.
    pub fn create_clock(&mut self, name: &str, sources: &[String]) {
        match self.clocks.iter_mut().find(|c| c.name == name) {
            Some(c) => c.sources = sources.to_vec(),
            None => self.clocks.push(ClockDef { name: name.to_string(), sources: sources.to_vec(), propagated: false }),
        }
        self.network_built = false;
    }
    /// `set_propagated_clock objects`.
    pub fn set_propagated_clock(&mut self, objects: &[ClockObject]) -> Result<(), String> {
        for o in objects {
            match o {
                ClockObject::Clock(n) => self.clock_mut(n)?.propagated = true,
                ClockObject::Pin(p) => {
                    self.propagated_pins.insert(p.clone());
                }
            }
        }
        self.network_built = false;
        Ok(())
    }
    /// `set_clock_latency delay objects` (no `-source`).
    pub fn set_clock_latency(&mut self, objects: &[ClockObject]) -> Result<(), String> {
        if self.network_built {
            return Err("set_clock_latency after the clock network was built: the reference reads it stale until the network is invalidated — not modelled".into());
        }
        for o in objects {
            match o {
                ClockObject::Clock(n) => self.clock_mut(n)?.propagated = false,
                ClockObject::Pin(p) => {
                    self.propagated_pins.remove(p);
                }
            }
        }
        Ok(())
    }
    /// An estimate built the clock network (`ensureClkNetwork`).
    pub fn network_read(&mut self) {
        self.network_built = true;
    }
    /// The same clocks, in the same order and propagation, and the same propagated pins: two modes
    /// that answer every clock question alike (whether their networks were read is not compared).
    pub fn same_definitions(&self, other: &Clocks) -> bool {
        self.clocks == other.clocks && self.propagated_pins == other.propagated_pins
    }
    fn clock_mut(&mut self, name: &str) -> Result<&mut ClockDef, String> {
        self.clocks.iter_mut().find(|c| c.name == name).ok_or_else(|| format!("clock {name} not found"))
    }
}

/// `estimateWireParasitic(drvr_pin, net)` for ONE net, from the driver the caller names — what
/// `ensureWireParasitic` runs on a net marked invalid or a driver with no pi model. `NoDriver`
/// when that pin is not on the net.
pub fn estimate_net(db: &Db, timing: &Timing<'_>, net: &str, drvr_pin: &str, alpha: f32, stt: SteinerBuilder<'_>) -> Res<NetEstimate> {
    estimate_net_with_skips(db, timing, &skips(db, timing)?, net, drvr_pin, alpha, stt)
}

/// [`estimate_net`] with the clock nets and constant pins the caller holds; they must describe the
/// design as it is now.
pub fn estimate_net_with_skips(db: &Db, timing: &Timing<'_>, skips: &Skips, net: &str, drvr_pin: &str, alpha: f32, stt: SteinerBuilder<'_>) -> Res<NetEstimate> {
    let pins = connected_pins_by_id(db, net)?;
    let Some(drvr) = pins.iter().find(|p| p.name == drvr_pin).cloned() else {
        return Ok(NetEstimate { net: net.to_string(), drivers: 0, drvr: None, decision: Decision::NoDriver });
    };
    let decision = estimate_wire_parasitic_drvr(db, timing, skips, net, &drvr, &pins, alpha, stt)?;
    Ok(NetEstimate { net: net.to_string(), drivers: 1, drvr: Some(drvr.name.clone()), decision })
}

/// `estimateWireParasitic(drvr, net)`: power, ground and special nets get nothing; a pad net its
/// own model; every other net the Steiner estimate.
#[allow(clippy::too_many_arguments)]
fn estimate_wire_parasitic_drvr(db: &Db, timing: &Timing<'_>, skips: &Skips, net: &str, drvr: &PinLoc, pins: &[PinLoc], alpha: f32, stt: SteinerBuilder<'_>) -> Res<Decision> {
    match db.net_sigtype(net).as_str() {
        "POWER" => return Ok(Decision::Power),
        "GROUND" => return Ok(Decision::Ground),
        _ => {}
    }
    if db.net_is_special(net) {
        return Ok(Decision::Special);
    }
    if is_pad_net(db, pins)? {
        return Ok(Decision::Pad { pins: pins.to_vec() });
    }
    estimate_wire_parasitic_steiner(db, timing, skips, net, drvr, pins, alpha, stt)
}

/// `estimateWireParasiticSteiner`, up to the tree: `isSkipPin(driver)`, then `makeSteinerTree`.
///
/// `isSkipPin`: a pin on the IDEAL clock network (its net is one the ideal-only walk reaches, per
/// clock and per pin — see [`Clocks`]) gets no network; nor does a pin the logic
/// simulation holds constant (a tie cell's output, or logic a constant decides — see `crate::sim`).
/// No SDC constant or disabled pin reaches here: those are refused before estimation.
#[allow(clippy::too_many_arguments)]
fn estimate_wire_parasitic_steiner(db: &Db, timing: &Timing<'_>, skips: &Skips, net: &str, drvr: &PinLoc, pins: &[PinLoc], alpha: f32, stt: SteinerBuilder<'_>) -> Res<Decision> {
    if skips.ideal_clock_nets.contains(net) {
        return Ok(Decision::Skip);
    }
    if skips.constants.contains(&drvr.name) {
        return Ok(Decision::Skip);
    }
    let (pinlocs, drvr_idx, tree) = make_steiner_tree(drvr, pins, alpha, stt);
    Ok(match tree {
        Some(tree) => {
            // isNonLeafClock: a CLOCK-typed net none of whose terminals is a clock terminal.
            let facts: Vec<crate::liberty::ITermClockFacts> = db
                .net_iterms(net)
                .iter()
                .map(|it| {
                    let (inst, term) = it.rsplit_once('/').unwrap_or((it, ""));
                    timing.liberty.map_or(crate::liberty::ITermClockFacts { has_liberty_port: false, is_reg_clk: false, cell_is_pad: false }, |l| l.iterm_facts(&db.inst_get_master(inst), term))
                })
                .collect();
            Decision::Tree { tree, drvr_idx, non_leaf_clock: crate::liberty::is_non_leaf_clock(db.net_sigtype(net) == "CLOCK", &facts) }
        }
        None => Decision::NoTree { pinlocs, drvr_idx },
    })
}

/// `makeSteinerTree(drvr_pin)`: the pins sorted by (x, y), the tree built from the driver's index,
/// then `setTree` (the driver's Steiner point: the first branch at its location). Returns the sorted
/// pins, the driver's index among them, and the tree — `None` with fewer than two pins or one not
/// placed.
///
/// The sort is `std::sort` — unstable: pins sharing a location are in `connectedPinIterator` order
/// on a net of fewer than 24 pins, and above that where libc++'s partitioning leaves them
/// ([`crate::order`]). Placement before legalization puts several loads on one point.
pub fn make_steiner_tree(drvr: &PinLoc, pins: &[PinLoc], alpha: f32, stt: SteinerBuilder<'_>) -> (Vec<PinLoc>, Option<usize>, Option<SteinerTree>) {
    let mut keyed: Vec<((i32, i32), usize)> = pins.iter().enumerate().map(|(k, p)| ((p.x, p.y), k)).collect();
    crate::order::libcxx_sort_by(&mut keyed, |a, b| a.0 < b.0);
    let pinlocs: Vec<PinLoc> = keyed.iter().map(|&(_, k)| pins[k].clone()).collect();
    let drvr_idx = pinlocs.iter().position(|p| p.name == drvr.name);
    if pinlocs.len() < 2 || pinlocs.iter().any(|p| !p.placed) {
        return (pinlocs, drvr_idx, None);
    }
    let x: Vec<i32> = pinlocs.iter().map(|p| p.x).collect();
    let y: Vec<i32> = pinlocs.iter().map(|p| p.y).collect();
    // `drvr_idx` starts at 0 in the reference and is overwritten only when the driver is found.
    let tree = stt(&x, &y, drvr_idx.unwrap_or(0), alpha);
    let drvr_pt = tree.branch.iter().position(|b| b.x == drvr.x && b.y == drvr.y);
    let t = SteinerTree { pinlocs: pinlocs.clone(), tree, drvr_pt };
    (pinlocs, drvr_idx, Some(t))
}

/// `EstimateParasitics::makeSteinerTree(drvr_pin)` as a caller asks for it directly (the resizer
/// does, per driver): the flat pins of the driver's net in `connectedPinIterator` order, then
/// [`make_steiner_tree`] — with NONE of the estimate's own checks (pad net, ideal clock), which
/// belong to `estimateWireParasitic`, not to the tree. `None` when the net has fewer than two pins,
/// one is not placed, or the driver is not on it.
pub fn make_steiner_tree_for_driver(db: &Db, net: &str, drvr_pin: &str, alpha: f32, stt: SteinerBuilder<'_>) -> Res<Option<SteinerTree>> {
    let pins = connected_pins_by_id(db, net)?;
    let Some(drvr) = pins.iter().find(|p| p.name == drvr_pin).cloned() else { return Ok(None) };
    Ok(make_steiner_tree(&drvr, &pins, alpha, stt).2)
}

/// The decisions as the instrumented reference prints them (`VYGE|…`).
pub fn trace(nets: &[NetEstimate]) -> String {
    let pins_line = |net: &str, pins: &[PinLoc], drvr_idx: Option<usize>| {
        let ps: String = pins.iter().map(|p| format!("{}@{},{};", p.name, p.x, p.y)).collect();
        format!("VYGE|pins|{net}|drvr_idx={}|{ps}\n", drvr_idx.map_or(-1, |i| i as i64))
    };
    let mut t = String::new();
    // The work list is built for every net before any is estimated: its lines come first.
    for n in nets {
        t.push_str(&format!("VYGE|net|{}|drivers={}|drvr={}\n", n.net, n.drivers, n.drvr.as_deref().unwrap_or("")));
    }
    for n in nets {
        let kind = match &n.decision {
            Decision::NoDriver => continue,
            Decision::Power => "power",
            Decision::Ground => "ground",
            Decision::Special => "special",
            Decision::Pad { .. } => "pad",
            _ => "steiner",
        };
        t.push_str(&format!("VYGE|kind|{}|{kind}\n", n.net));
        match &n.decision {
            Decision::Skip => t.push_str(&format!("VYGE|skip|{}\n", n.net)),
            Decision::NoTree { pinlocs, drvr_idx } => {
                t.push_str(&pins_line(&n.net, pinlocs, *drvr_idx));
                if pinlocs.len() >= 2 {
                    t.push_str(&format!("VYGE|noplace|{}\n", n.net));
                }
            }
            Decision::Tree { tree, drvr_idx, non_leaf_clock } => {
                t.push_str(&pins_line(&n.net, &tree.pinlocs, *drvr_idx));
                let br: String = tree.tree.branch.iter().map(|b| format!("{},{},{};", b.x, b.y, b.n)).collect();
                let dp = tree.drvr_pt.map_or(-1, |p| p as i64);
                t.push_str(&format!("VYGE|tree|{}|pins={}|drvr_pt={dp}|{br}\n", n.net, tree.pinlocs.len()));
                t.push_str(&format!("VYGE|clk|{}|{}\n", n.net, *non_leaf_clock as i32));
            }
            _ => {}
        }
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;

    fn est(net: &str, decision: Decision) -> NetEstimate {
        let drivers = usize::from(!matches!(decision, Decision::NoDriver));
        NetEstimate { net: net.into(), drivers, drvr: (drivers == 1).then(|| format!("{net}_d")), decision }
    }

    /// Reference rule (OpenSTA `Sdc::makeClock` at the 4155ac3 pin): a fresh clock is ideal, a
    /// named redefinition keeps its propagation; a latency on a pin removes that pin's propagation
    /// and leaves the clock's.
    #[test]
    fn a_redefined_clock_keeps_its_propagation() {
        let mut c = Clocks::default();
        c.create_clock("a", &["pa".into()]);
        c.create_clock("b", &["pb".into()]);
        assert_eq!(c.ideal_sources(), ["pa", "pb"], "fresh clocks are ideal");
        c.set_propagated_clock(&[ClockObject::Clock("a".into()), ClockObject::Pin("u1/Z".into())]).unwrap();
        c.create_clock("a", &["pa2".into()]);
        assert_eq!(c.ideal_sources(), ["pb"], "the redefinition of a keeps it propagated");
        assert_eq!(c.sources(), ["pa2", "pb"]);
        c.set_clock_latency(&[ClockObject::Pin("u1/Z".into())]).unwrap();
        assert!(c.propagated_pins.is_empty());
        assert_eq!(c.ideal_sources(), ["pb"], "a pin latency leaves the clock propagated");
        assert!(c.set_propagated_clock(&[ClockObject::Clock("nope".into())]).is_err());
    }

    /// Reference rule (OpenSTA: `Sim` and `ClkNetwork` are each computed once per netlist state
    /// and read by every caller): skips for one design state under a second simulation keep the
    /// first walk's clock nets and take the second simulation's constants — what
    /// `skips_with_constants` gives from those constants, without walking the clock network again.
    #[test]
    fn skips_under_other_constants_keep_the_clock_walk() {
        let nets = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<BTreeSet<String>>();
        for propagated in [false, true] {
            let timing = Timing { liberty: None, clock_sources: vec!["clk".into()], propagated };
            let base = Skips::from_parts(nets(&["clk", "clknet_0"]), nets(&["tie/Y"]), &timing);
            let values: std::collections::BTreeMap<crate::sim::Pin, bool> = [(crate::sim::Pin::ITerm("tie".into(), "Y".into()), true), (crate::sim::Pin::Port("te".into()), false)].into_iter().collect();
            let s = base.with_constants(&values, &timing);
            assert_eq!(s.clock_nets(), base.clock_nets(), "the clock walk is kept");
            assert_eq!(s.constant_pins(), &nets(&["te", "tie/Y"]), "the constants are the second simulation's");
            let none = BTreeSet::new();
            assert_eq!(s.ideal_clock_nets(), if propagated { &none } else { base.clock_nets() });
        }
    }

    fn pin(name: &str, is_port: bool) -> PinLoc {
        PinLoc { name: name.into(), is_port, x: 0, y: 0, placed: true }
    }

    /// Reference rule (`makeSteinerTree` sorts the pins by location with `std::sort`): above 24 pins
    /// those sharing a location are where libc++'s partitioning leaves them, not in the order they
    /// came. 30 pins on four points; the order is libc++'s own for those keys.
    #[test]
    fn pins_at_one_location_are_in_the_references_sort_order() {
        let pins: Vec<PinLoc> = (0..30).map(|i| PinLoc { x: i * 7 % 4, ..pin(&format!("u{i}/A"), false) }).collect();
        let no_tree = |_: &[i32], _: &[i32], _: usize, _: f32| SttTree { deg: 0, branch: Vec::new() };
        let names: Vec<String> = make_steiner_tree(&pins[0], &pins, 0.0, &no_tree).0.into_iter().map(|p| p.name).collect();
        let libcxx = [8, 28, 24, 20, 4, 16, 0, 12, 15, 11, 7, 19, 3, 23, 27, 10, 14, 6, 18, 22, 2, 26, 9, 13, 5, 17, 21, 25, 1, 29];
        assert_eq!(names, libcxx.map(|i: i32| format!("u{i}/A")));
    }

    /// Reference rule (odb `dbNet::getFirstDriverTerm` at the f11b4276 pin, `2a3442396f`): block
    /// terminals are scanned BEFORE instance terminals, each in list order; at 4155ac31 instance
    /// terminals came first. Witness: an input port beside a bidirect pad pin (`make_parasitics4`'s
    /// `in1`) is driven by the port now.
    #[test]
    fn a_port_drives_before_an_instance_terminal() {
        let pins = [pin("pad/PAD", false), pin("u1/Z", false), pin("in1", true), pin("in2", true)];
        let every = |_: &PinLoc| true;
        assert_eq!(first_driver_of(&pins, every, every).unwrap().name, "in1", "the first accepted port wins over earlier instance terminals");
        assert_eq!(first_driver_of(&pins, |p| p.name == "in2", every).unwrap().name, "in2", "ports in list order, the first ACCEPTED");
        assert_eq!(first_driver_of(&pins, |_| false, |p| p.name == "u1/Z").unwrap().name, "u1/Z", "no accepted port: the first accepted instance terminal");
        assert!(first_driver_of(&pins, |_| false, |_| false).is_none());
    }

    /// Reference rule (estimateWireParasitics at the 4155ac3 pin): the work list, every net with
    /// its first driver, is built in one pass before the per-net estimates run, so every net's
    /// driver line precedes the first net's estimate.
    #[test]
    fn every_driver_is_found_before_any_net_is_estimated() {
        let t = trace(&[est("a", Decision::Skip), est("p", Decision::NoDriver), est("b", Decision::Power)]);
        let lines: Vec<&str> = t.lines().collect();
        assert_eq!(lines, [
            "VYGE|net|a|drivers=1|drvr=a_d",
            "VYGE|net|p|drivers=0|drvr=",
            "VYGE|net|b|drivers=1|drvr=b_d",
            "VYGE|kind|a|steiner",
            "VYGE|skip|a",
            "VYGE|kind|b|power",
        ]);
    }
}
