FeatureScript 3044;
import(path : "onshape/std/geometry.fs", version : "3044.0");

/* GENERATED, do not hand-edit: the next push overwrites the whole studio.
 *   python analysis/mechanism/horn_drive_coupons.py --push
 * Print coupons for the racetrack-bar horn drive: a dummy horn, the bar, and a
 * crank end per slot clearance (0.00, 0.10, 0.15, 0.20 mm a side; 1-4 dimples, tightest first).
 * Dimensions from the yamls via analysis/mechanism/horn_drive.py gather(). */

annotation { "Feature Type Name" : "Horn coupon" }
export const hornCoupon = defineFeature(function(context is Context, id is Id, definition is map)
    precondition
    {
    }
    {
        const hexPrism = function(ctx is Context, hid is Id, x is number, z0 is number, z1 is number)
        {
            const sk = newSketchOnPlane(ctx, hid + "sk", {"sketchPlane": plane(vector(x, 0, z0) * millimeter, vector(0, 0, 1))});
            skRegularPolygon(sk, "hex", {"center": vector(0, 0) * millimeter, "firstVertex": vector(8.6603, 0) * millimeter, "sides": 6});
            skSolve(sk);
            opExtrude(ctx, hid + "ex", {"entities": qSketchRegion(hid + "sk"), "direction": vector(0, 0, 1),
                                           "endBound": BoundingType.BLIND, "endDepth": (z1 - z0) * millimeter});
            opDeleteBodies(ctx, hid + "del", {"entities": qCreatedBy(hid + "sk")});
        };
        const cyl = function(ctx is Context, hid is Id, x is number, y is number, z0 is number, z1 is number, r is number)
        {
            fCylinder(ctx, hid, {"bottomCenter": vector(x, y, z0) * millimeter, "topCenter": vector(x, y, z1) * millimeter,
                                    "radius": r * millimeter});
        };
        // union a part's pieces, subtract its cutters (ids <tag>Cut...), name it
        const part = function(ctx is Context, hid is Id, tag is string, label is string)
        {
            // the part's body, whichever of its own, union or subtract operations it is attributed to
            const q = qBodyType(qUnion([qCreatedBy(hid + tag, EntityType.BODY), qCreatedBy(hid + (tag ~ "U"), EntityType.BODY),
                                        qCreatedBy(hid + (tag ~ "S"), EntityType.BODY), qCreatedBy(hid + (tag ~ "Env"), EntityType.BODY),
                                        qCreatedBy(hid + (tag ~ "EnvU"), EntityType.BODY), qCreatedBy(hid + (tag ~ "I"), EntityType.BODY)]),
                                BodyType.SOLID);
            if (size(evaluateQuery(ctx, q)) > 1)
                opBoolean(ctx, hid + (tag ~ "U"), {"tools": q, "operationType": BooleanOperationType.UNION});
            const cuts = qBodyType(qCreatedBy(hid + (tag ~ "Cut"), EntityType.BODY), BodyType.SOLID);
            opBoolean(ctx, hid + (tag ~ "S"), {"targets": q, "tools": cuts, "operationType": BooleanOperationType.SUBTRACTION});
            setProperty(ctx, {"entities": q, "propertyType": PropertyType.NAME, "value": label});
        };
        hexPrism(context, id + "horn" + "hex", -26.0000, 0, 13.6603);
        cyl(context, id + "hornEnv" + "base", -26.0000, 0, -0.1, 10.0000, 9.6603);
        fCone(context, id + "hornEnv" + "cham", {"bottomCenter": vector(-26.0000, 0, 10.0000) * millimeter, "topCenter": vector(-26.0000, 0, 10.6603) * millimeter, "bottomRadius": 8.6603 * millimeter, "topRadius": 8.0000 * millimeter});
        cyl(context, id + "hornEnv" + "face", -26.0000, 0, 10.6603, 13.7603, 8.0000);
        opBoolean(context, id + "hornEnvU", {"tools": qBodyType(qCreatedBy(id + "hornEnv", EntityType.BODY), BodyType.SOLID), "operationType": BooleanOperationType.UNION});
        opBoolean(context, id + "hornI", {"tools": qBodyType(qUnion([qCreatedBy(id + "horn", EntityType.BODY), qCreatedBy(id + "hornEnv", EntityType.BODY), qCreatedBy(id + "hornEnvU", EntityType.BODY)]), BodyType.SOLID), "operationType": BooleanOperationType.INTERSECTION});
        cyl(context, id + "hornCut" + "p0", -20.0000, 0.0000, 9.6603, 13.7603, 0.8000);
        cyl(context, id + "hornCut" + "p1", -26.0000, 6.0000, 9.6603, 13.7603, 0.8000);
        cyl(context, id + "hornCut" + "p2", -32.0000, 0.0000, 9.6603, 13.7603, 0.8000);
        cyl(context, id + "hornCut" + "p3", -26.0000, -6.0000, 9.6603, 13.7603, 0.8000);
        part(context, id, "horn", "dummy horn");
        cyl(context, id + "bar" + "enda", -6.0000, 0, 0, 5.2000, 2.7500);
        cyl(context, id + "bar" + "endb", 6.0000, 0, 0, 5.2000, 2.7500);
        fCuboid(context, id + "bar" + "mid", {"corner1": vector(-6.0000, -2.7500, 0) * millimeter, "corner2": vector(6.0000, 2.7500, 5.2000) * millimeter});
        cyl(context, id + "barCut" + "shanka", -6.0000, 0, -0.1, 5.3000, 1.0500);
        cyl(context, id + "barCut" + "cba", -6.0000, 0, 3.4000, 5.3000, 1.8500);
        cyl(context, id + "barCut" + "shankb", 6.0000, 0, -0.1, 5.3000, 1.0500);
        cyl(context, id + "barCut" + "cbb", 6.0000, 0, 3.4000, 5.3000, 1.8500);
        part(context, id, "bar", "bar");
        hexPrism(context, id + "crank0" + "hex", 26.0000, 0, 11.5000);
        fCone(context, id + "crank0" + "flare", {"bottomCenter": vector(26.0000, 0, 10.0000) * millimeter, "topCenter": vector(26.0000, 0, 11.5000) * millimeter, "bottomRadius": 7.5000 * millimeter, "topRadius": 9.0000 * millimeter});
        cyl(context, id + "crank0" + "journal", 26.0000, 0, 11.5000, 21.0000, 9.0000);
        fCuboid(context, id + "crank0Cut" + "slot", {"corner1": vector(16.0000, -2.7500, 15.5000) * millimeter, "corner2": vector(36.0000, 2.7500, 21.1000) * millimeter});
        cyl(context, id + "crank0Cut" + "mark0", 26.0000, 6.5000, 20.4000, 21.1000, 0.7500);
        part(context, id, "crank0", "crank end, on size");
        hexPrism(context, id + "crank1" + "hex", 52.0000, 0, 11.5000);
        fCone(context, id + "crank1" + "flare", {"bottomCenter": vector(52.0000, 0, 10.0000) * millimeter, "topCenter": vector(52.0000, 0, 11.5000) * millimeter, "bottomRadius": 7.5000 * millimeter, "topRadius": 9.0000 * millimeter});
        cyl(context, id + "crank1" + "journal", 52.0000, 0, 11.5000, 21.0000, 9.0000);
        fCuboid(context, id + "crank1Cut" + "slot", {"corner1": vector(42.0000, -2.8500, 15.5000) * millimeter, "corner2": vector(62.0000, 2.8500, 21.1000) * millimeter});
        cyl(context, id + "crank1Cut" + "mark0", 50.7500, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank1Cut" + "mark1", 53.2500, 6.5000, 20.4000, 21.1000, 0.7500);
        part(context, id, "crank1", "crank end, 0.10 a side");
        hexPrism(context, id + "crank2" + "hex", 78.0000, 0, 11.5000);
        fCone(context, id + "crank2" + "flare", {"bottomCenter": vector(78.0000, 0, 10.0000) * millimeter, "topCenter": vector(78.0000, 0, 11.5000) * millimeter, "bottomRadius": 7.5000 * millimeter, "topRadius": 9.0000 * millimeter});
        cyl(context, id + "crank2" + "journal", 78.0000, 0, 11.5000, 21.0000, 9.0000);
        fCuboid(context, id + "crank2Cut" + "slot", {"corner1": vector(68.0000, -2.9000, 15.5000) * millimeter, "corner2": vector(88.0000, 2.9000, 21.1000) * millimeter});
        cyl(context, id + "crank2Cut" + "mark0", 75.5000, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank2Cut" + "mark1", 78.0000, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank2Cut" + "mark2", 80.5000, 6.5000, 20.4000, 21.1000, 0.7500);
        part(context, id, "crank2", "crank end, 0.15 a side");
        hexPrism(context, id + "crank3" + "hex", 104.0000, 0, 11.5000);
        fCone(context, id + "crank3" + "flare", {"bottomCenter": vector(104.0000, 0, 10.0000) * millimeter, "topCenter": vector(104.0000, 0, 11.5000) * millimeter, "bottomRadius": 7.5000 * millimeter, "topRadius": 9.0000 * millimeter});
        cyl(context, id + "crank3" + "journal", 104.0000, 0, 11.5000, 21.0000, 9.0000);
        fCuboid(context, id + "crank3Cut" + "slot", {"corner1": vector(94.0000, -2.9500, 15.5000) * millimeter, "corner2": vector(114.0000, 2.9500, 21.1000) * millimeter});
        cyl(context, id + "crank3Cut" + "mark0", 100.2500, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank3Cut" + "mark1", 102.7500, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank3Cut" + "mark2", 105.2500, 6.5000, 20.4000, 21.1000, 0.7500);
        cyl(context, id + "crank3Cut" + "mark3", 107.7500, 6.5000, 20.4000, 21.1000, 0.7500);
        part(context, id, "crank3", "crank end, 0.20 a side");
    });
