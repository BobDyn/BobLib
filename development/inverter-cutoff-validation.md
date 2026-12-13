# Inverter cutoff initialization expectation

The continuous 1 V voltage derating band intentionally changes the available
regenerative-power limit near the upper bus cutoff. The animation-enabled
VehicleSim fixture initializes with V_dc=587.9888390900082 V and V_dc_max=588 V.
Its unconstrained regenerative limit is 120542.1686746988 W.
The expected active limit is therefore
`120542.1686746988 * (588 - 587.9888390900082) / 1 = 1345.360294789705 W`.

Clean builds of unchanged main 4f627f8 and component fix 4fd22b8 on OpenModelica
1.27.0-cmake exported all initialization variables. Only
`inverter.P_reg_max_active` differs above 1e-8. The maximum difference among all
other numeric values is 4.49085e-14. Requested and delivered motor power remain
zero, and DC voltage, current and standby power agree.

The baseline edit is restricted to this fixture's sum, absolute sum and diagnostic
value hash. Both sums change by the analytically predicted -119196.8083799091.
Variable counts, names, maximum magnitude and every other fixture are unchanged.
This is an intentional availability-limit change, not a regenerated physical
reference. Closed resistive-bus tests independently exercise motoring,
regeneration and voltages outside both limits.
