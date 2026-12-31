# tier: integration
"""Invulnerable for some ticks after a hit (#175 item 3, `Rules.hit`).

The rules come from text tables: `hurt` is a 30-tick effect that grants the tag State.Hurt; physical damage is refused
under that tag and gives the effect; fire has neither.

  ordinary   a hit every tick for 100 ticks lands at ticks 1, 31, 61, 91 and nowhere else; the ticks left go 30, 29, ...,
             1, 0 and are what a game blinks with
  kinds      fire lands while physical is refused; burning (a periodic effect) neither gives the tag nor is refused; a tag
             set by something else (a dash) refuses as well
  edges      two hits in one tick: the first lands; a hit that resistance or a dead target takes to 0 gives nothing; one
             that the shield takes whole does; a killing hit; no rule set: every hit lands, as before
  callers    `deal_damage`, `projectile_damage` and an ability all go through it; `hits_through` leaves out refused hits, so
             that they push nobody
  save       bytes taken in the middle carry the time left
  errors     a bad type, effect or key raises
"""
from harness.runner import Suite
from geometry.vec import Vec3, length
from gameplay.abilities import Abilities, AbilityDef
from gameplay.character import CharacterController
from gameplay.combat import HitResult
from gameplay.hit_pipeline import DamageEvent, deal_damage, hits_through, knockback, projectile_damage
from gameplay.movement import Mover
from gameplay.projectile import ProjectileHit
from gameplay.rules import Actor, EffectDef, FX, Rules, TagRegistry, actor_from_bytes, actor_to_bytes
from gameplay.rules_table import load_damage_types, load_effects
from scheduler.events import Channel

comptime HEALTH = 0
comptime PHYSICAL = 0
comptime FIRE = 1
comptime Z = Vec3(0, 0, 0, 0)

comptime EFFECTS = """
hurt  kind=duration duration=30 attr=health op=add value=0 grants=State.Hurt
burn  kind=periodic duration=40 period=10 attr=health op=add value=-1.0
heal  kind=instant attr=health op=add value=5.0
"""

comptime DAMAGE = """
# type     refused under        given by a hit that lands
physical   immune=State.Hurt    after_hit=hurt
fire
"""


struct Setup(Movable):
    var rules: Rules
    var tags: TagRegistry
    var effects: Dict[String, Int]
    var actors: List[Actor]

    def __init__(out self, damage: String = DAMAGE) raises:
        self.rules = Rules(HEALTH)
        self.tags = TagRegistry()
        self.effects = Dict[String, Int]()
        self.actors = List[Actor]()
        load_effects(EFFECTS, self.rules, self.tags, ["health"], self.effects)
        load_damage_types(damage, self.rules, self.tags, ["physical", "fire"], self.effects)
        for _ in range(3):
            var a = Actor(1, 2)
            a.attrs.set_base(HEALTH, 100 * FX)
            self.actors.append(a^)

    def health(self, a: Int = 0) -> Int:
        return self.actors[a].attrs.base[HEALTH] // FX

    def hit(mut self, amount: Int, dtype: Int, a: Int = 0) -> Int:
        return self.rules.hit(self.actors[a], a, amount * FX, dtype, 7) // FX

    def left(self, a: Int = 0) raises -> Int:
        return self.rules.ticks_left(self.actors[a], self.effects["hurt"])


def swing(owner: Int) -> HitResult:
    return HitResult(0, owner, 0, Z, Z, Vec3(1, 0, 0, 0), 1)


def ordinary(mut s: Suite) raises:
    var w = Setup()
    var landed = List[Int]()
    var left = List[Int]()
    for _ in range(100):
        w.rules.step(w.actors)
        if w.hit(5, PHYSICAL) > 0:
            landed.append(w.rules.tick)
        left.append(w.left())
    print("  a hit every tick lands at", landed[0], landed[1], landed[2], landed[3], " health", w.health(), " ticks left", left[0], left[1], left[29], left[30])
    s.check(len(landed) == 4 and landed[0] == 1 and landed[1] == 31 and landed[2] == 61 and landed[3] == 91 and w.health() == 80, "a hit every tick: one in 30 lands")
    var down = True
    for k in range(30):
        down = down and left[k] == 30 - k
    s.check(down, "the ticks left count down from 30")
    var once = Setup()
    _ = once.hit(5, PHYSICAL)
    for _ in range(29):
        once.rules.step(once.actors)
    var last = once.left()
    once.rules.step(once.actors)
    s.check(last == 1 and once.left() == 0 and once.left(1) == 0, "0 left once it is over, and for one never hit")


def kinds(mut s: Suite) raises:
    var w = Setup()
    s.check(w.hit(10, FIRE) == 10 and w.left() == 0 and w.hit(10, PHYSICAL) == 10 and w.hit(10, FIRE) == 10 and w.hit(10, PHYSICAL) == 0 and w.health() == 70, "fire gives nothing and is not refused; physical is")
    _ = w.rules.apply(w.actors[0], w.effects["burn"], 1)
    for _ in range(25):
        w.rules.step(w.actors)
    s.check(w.health() == 68 and w.left() == 5, "burning goes on under it and does not renew it")
    var d = Setup()
    _ = d.rules.apply(d.actors[1], d.effects["burn"], 1)
    for _ in range(10):
        d.rules.step(d.actors)
    s.check(d.health(1) == 99 and d.left(1) == 0, "burning does not give it")
    d.actors[1].tags = d.tags.with_parents(d.tags.intern("State.Hurt"))
    s.check(d.hit(10, PHYSICAL, 1) == 0 and d.left(1) == 0 and d.rules.refuses(d.actors[1], PHYSICAL) and not d.rules.refuses(d.actors[1], FIRE), "the same tag from elsewhere (a dash) refuses too")


def edges(mut s: Suite) raises:
    var w = Setup()
    s.check(w.hit(10, PHYSICAL) == 10 and w.hit(90, PHYSICAL) == 0 and w.health() == 90, "two hits in one tick: the first lands")
    w.actors[1].resist[PHYSICAL] = FX
    s.check(w.hit(10, PHYSICAL, 1) == 0 and w.left(1) == 0 and w.hit(0, PHYSICAL, 2) == 0 and w.left(2) == 0, "a hit resisted whole, or of 0, gives nothing")
    w.actors[2].shield = 50 * FX
    s.check(w.hit(10, PHYSICAL, 2) == 0 and w.actors[2].shield == 40 * FX and w.left(2) == 30, "one that the shield takes whole gives it")
    var k = Setup()
    s.check(k.hit(500, PHYSICAL) == 100 and k.actors[0].dead and k.left() == 0 and k.hit(5, PHYSICAL) == 0 and len(k.rules.deaths) == 1, "a killing hit: dead once, no time left to blink")
    var off = Setup("")
    s.check(off.hit(10, PHYSICAL) == 10 and off.hit(10, PHYSICAL) == 10 and off.left() == 0, "without a rule every hit lands")


def callers(mut s: Suite) raises:
    var w = Setup()
    var ch = Channel[DamageEvent]()
    var rd = ch.register_reader()
    var both: List[HitResult] = [swing(0), swing(1)]
    var first = deal_damage(both, w.rules, w.actors, 10 * FX, PHYSICAL, 7, ch)
    w.rules.step(w.actors)
    var shot: List[ProjectileHit] = [ProjectileHit(0, 0, Z, Z, Z, .stop, 1), ProjectileHit(0, 2, Z, Z, Z, .stop, 1)]
    var second = projectile_damage(shot, [0, 1, 2], w.rules, w.actors, 10 * FX, 10, 50, 0.25, PHYSICAL, 7, ch)
    var ev = List[DamageEvent]()
    ch.read(rd, ev)
    s.check(first == 20 * FX and second == 10 * FX and w.health(0) == 90 and w.health(2) == 90 and len(ev) == 4 and ev[2].amount == 0, "a blade, then a shot a tick later: the shot takes nothing from the one the blade hit")
    var ab = Abilities()
    var bolt = ab.define(AbilityDef(0, 0, HEALTH, 0, -1, 0, 3, 10 * FX, PHYSICAL, -1))
    w.actors.append(Actor(1, 2))
    w.actors[3].attrs.set_base(HEALTH, 100 * FX)
    _ = ab.activate(w.rules, w.actors, 3, bolt, [0, 3])
    s.check(w.health(0) == 90 and w.health(3) == 90 and w.left(3) == 30, "an ability is refused the same way, and gives it")

    var k = Setup()
    _ = k.hit(1, PHYSICAL, 0)
    var movers = List[Mover]()
    for _ in range(2):
        movers.append(Mover(CharacterController(Vec3(0, 1, 0, 0))))
    var open = hits_through(both, k.rules, k.actors, PHYSICAL)
    knockback(open, movers, 3)
    s.check(len(open) == 1 and open[0].owner == 1 and length(movers[0].ext) == 0 and length(movers[1].ext) == 3, "only the hit that gets through pushes")
    var stray: List[HitResult] = [swing(3), swing(-1)]
    s.check(len(hits_through(stray, k.rules, k.actors, PHYSICAL)) == 0, "hits on nobody are left out")


def save(mut s: Suite) raises:
    var w = Setup()
    _ = w.hit(10, PHYSICAL)
    for _ in range(12):
        w.rules.step(w.actors)
    w.actors[0] = actor_from_bytes(actor_to_bytes(w.actors[0]))
    var kept = w.left()
    var n = 0
    while w.hit(1, PHYSICAL) == 0 and n < 100:
        w.rules.step(w.actors)
        n += 1
    s.check(kept == 18 and n == 18, "read back 12 ticks in: 18 left, and the hit after that lands")


def errors(mut s: Suite) raises:
    var bad: List[String] = ["cold", "physical immune", "physical colour=red", "physical after_hit=nonesuch", "physical after_hit=heal", "physical after_hit=burn"]
    var n = 0
    for b in bad:
        try:
            _ = Setup("\n" + b)
        except e:
            n += Int("line 2" in String(e))
    var w = Setup()
    for t in [-1, 64]:
        try:
            w.rules.set_hit_rule(t, 0, -1)
        except:
            n += 1
    try:
        w.rules.set_hit_rule(0, 0, 99)
    except:
        n += 1
    s.check(n == 9, "an unknown type, key or effect, or one that is no timed effect, raises")


def main() raises:
    var s = Suite("hurt")
    ordinary(s)
    kinds(s)
    edges(s)
    callers(s)
    save(s)
    errors(s)
    s.finish()
