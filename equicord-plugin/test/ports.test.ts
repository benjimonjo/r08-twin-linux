import assert from "node:assert/strict";
import { test } from "node:test";

import { portFor } from "../r08Twin/ports.ts";

test("each account can have its own port", () => {
    const pairs = "mymain: 42808, MyAlt:42809\nbroken: x";
    assert.equal(portFor("myalt", pairs, 42808), 42809);
    assert.equal(portFor("mymain", pairs, 42000), 42808);
    assert.equal(portFor("someone", pairs, 42808), 42808);
    assert.equal(portFor("broken", pairs, 42808), 42808);
    assert.equal(portFor(undefined, pairs, 42808), 42808);
    assert.equal(portFor("myalt", "", 42808), 42808);
});
