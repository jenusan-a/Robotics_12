# Supervisor feedback on the proposal

From Mohammadhossein Mamduhi, Wed 28 Oct 2026, 00:39. Copied verbatim.

---

Your proposal is well focused and presents a clear autonomous robotics task in an initially unknown environment. The robot must first construct and use a map, identify suitable unmarked parking spaces, assess whether they are genuinely usable, and then plan and execute a reverse parking manoeuvre. I particularly like the distinction between simply checking whether the robot fits at the final parking pose and checking whether there is actually a feasible collision-free manoeuvre that can bring the robot there. This gives you a clear research question and a meaningful baseline for comparison. The use of different vehicle angles, restricted approaches and irregular gaps should also produce useful test cases, while your proposed evaluation considers both incorrect space-selection decisions and the quality and safety of the resulting parking manoeuvre. Overall, the scope is technically substantial and well structured. One aspect that could be developed further is how uncertainty in the robot-generated map and pose estimate influences the feasibility decision, since the proposed geometric checks currently risk treating estimated obstacle boundaries as more precise than they really are.

As you develop the project, pay particular attention to the interaction between mapping uncertainty and the parking-space feasibility decision. Parking involves relatively small clearances, so even modest localisation or map errors can turn an apparently feasible manoeuvre into an unsafe one, particularly around partially observed or occluded vehicle corners. Rather than using only fixed safety margins, consider whether the confidence you have in the observed boundaries should influence how conservatively a space is accepted. This could provide an additional useful dimension to your central comparison without requiring a major change to the project.

Also be clear about how candidate parking spaces are generated from an unmarked environment. The robot should infer potentially usable free-space regions from its sensor-derived map rather than rely on predefined parking locations. Because you are using a car-like robot, the manoeuvre planner must also genuinely respect steering limits and non-holonomic motion constraints; a geometrically clear path is not necessarily one that the vehicle can physically execute. Finally, make sure that your evaluation includes cases close to the feasibility boundary, instead of only obviously valid and invalid spaces, because these are the situations in which checking the complete manoeuvre, and accounting for sensing and mapping uncertainty, should provide the most informative results.

Good luck!

---

## The five asks, in short

1. **Map and pose uncertainty should influence the feasibility decision.** Fixed margins treat
   estimated boundaries as exact. Consider scaling conservatism by confidence in observed
   boundaries, especially partially observed or occluded corners. (Optional extra dimension.)
2. **Candidate spaces must come from the sensor-derived map**, not predefined locations.
3. **The planner must respect steering limits and non-holonomic constraints.**
4. **Evaluate cases near the feasibility boundary**, not only clearly valid or invalid ones.
5. **Keep the central comparison:** final-pose-only check vs final pose plus manoeuvre.
