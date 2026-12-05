/*
 * Several Discord accounts can use the app in turn: each gets its own port, and the app's Settings choose the port
 * it listens on, and so the account.
 */

/** The port for this account: its own from "name: port" pairs, or the usual one. */
export function portFor(account: string | undefined, pairs: string, usual: number): number {
    for (const pair of pairs.split(/[,;\n]/)) {
        const [name, port] = pair.split(":").map(s => s.trim());
        const n = Number(port);
        if (name && account && name.toLowerCase() === account.toLowerCase() && Number.isInteger(n) && n > 0 && n < 65536)
            return n;
    }
    return usual;
}
