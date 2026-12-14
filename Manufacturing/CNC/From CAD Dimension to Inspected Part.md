# From CAD Dimension to Inspected Part

A [[STEP]] model describes nominal geometry. It does not, by itself, establish which surfaces locate a part in use or how much variation an assembly will tolerate. Follow a two-hole mounting bracket from a drawing to the inspection bench: a cutter reaching its programmed coordinates and a bracket passing inspection are different claims.

---

## A bracket with two locating holes

Assume the drawing identifies the broad mounting face as datum feature A, a long side as B, and an end as C. The two holes have basic center coordinates `(10, 10)` and `(50, 10)` mm in that frame, diameter limits 6.00–6.10 mm, and a diametrical position tolerance of 0.20 mm at regardless of feature size relative to A, B, C. These are illustrative requirements, not a general design recommendation.

1. **Translate function into setup.** A primary plane supports the part; B establishes the side direction; C fixes the remaining in-plane location. A conventional 3-2-1 locating arrangement constrains six rigid-body degrees of freedom. Clamps seat the part onto locators; they must not bend the bracket into tolerance only while clamped.
2. **Set a work frame.** The work offset in [[G-Code]] maps the programmed origin to the setup on the machine. Probe or indicate the intended faces. A vise jaw is not automatically datum B: chips, burrs, or seating against a different face shift every hole together.
3. **Produce and release.** Drill/finish the holes and deburr without changing the functional edges. Check the part in the specified restraint condition. Tool runout changes hole form/size; a work-origin error can move both holes without changing their diameters or spacing.
4. **Inspect independently.** Establish the datum reference frame from the actual features using the drawing's rules, not a free best fit to the hole pattern. Measure hole sizes and locations; record the instrument, uncertainty, and part condition. A coordinate readout from the machine that made the part will not independently expose every setup error.

---

## Worked inspection: size passes, position fails

Suppose both holes measure 6.05 mm. At one cross-section the measured centers relative to A–B–C are `(10.08, 10.06)` and `(50.12, 10.05)` mm. For a circular diametrical tolerance zone the cross-section position deviation expressed as a diameter is $2\sqrt{\Delta x^2+\Delta y^2}$, **not** a ±0.20 mm box on each axis.

| Hole | Δx | Δy | Diametrical deviation | Against Ø0.20 mm |
|---|---:|---:|---:|---|
| First | +0.08 mm | +0.06 mm | 0.200 mm | Exactly at nominal limit; uncertainty and decision rule matter |
| Second | +0.12 mm | +0.05 mm | 0.260 mm | Outside nominal zone despite passing diameter |

This 2D check illustrates position, not complete certification of the 3D feature. For a through-hole, assess the derived axis over its controlled length; a tilted axis can pass one slice. At **RFS**, a larger hole gives no bonus position tolerance. An MMC modifier would change the analysis; don't assume one not shown on the drawing.

---

## Match the inspection to the requirement

| Instrument or method | Useful for | What it misses |
|---|---|---|
| Caliper | Quick gross size or spacing check | Accurate bore axis/location relative to three datums |
| Pin gauges | Bracketing hole size or simple functional checks | Pattern position from individual pins alone |
| Height gauge + surface plate | Distances/heights from a reference plane | Full axis geometry without a suitable setup |
| Coordinate measuring machine | Datum alignment, bore axes, position | A bad datum simulation or inappropriate sampling strategy |
| Functional fixture | Repeatable assembly-like acceptance when properly designed | Root cause and actual measured error |

**Tolerance stack:** if a location is dimensioned via two successive ±0.10 mm offsets, the worst-case endpoint deviation is ±0.20 mm in that direction. An independent direct dimension from the functional datum avoids that particular chain. Root-sum-square is not a worst-case guarantee. If an assembly binds, distinguish pattern shift, spacing error, hole size, and angular misalignment before changing the nominal CAD geometry.

---

## Related notes and sources

- [[CNC]], [[G-Code]], [[Haas VF2]], [[STEP]] — machine, program, work frame, and exchange geometry.
- [NIST: geometric dimensioning and tolerancing for digital manufacturing](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=936463) and [NIST review of geometric tolerancing and inspection algorithms](https://nvlpubs.nist.gov/nistpubs/Legacy/IR/nistir4509.pdf). Use the drawing's specified standard and inspection decision rule for actual acceptance.
