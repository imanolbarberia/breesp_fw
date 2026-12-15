import {Zcl} from 'zigbee-herdsman';
import {access, composite, enum as exposeEnum, text} from 'zigbee-herdsman-converters/lib/exposes';
import {deviceAddCustomCluster} from 'zigbee-herdsman-converters/lib/modernExtend';

const clusterName = 'breespFan';
const endpointId = 1;
const property = 'press_button';

const cluster = {
    name: clusterName,
    ID: 0xFC00,
    attributes: {},
    commands: {
        pressButton: {
            name: 'pressButton',
            ID: 0x00,
            parameters: [
                {name: 'controllerId', type: Zcl.DataType.UINT16},
                {name: 'action', type: Zcl.DataType.UINT8},
            ],
        },
    },
    commandsResponse: {},
};

const actions = new Map([
    ['light_toggle', 0x0D],
    ['power_toggle', 0x03],
    ['speed_1', 0x05],
    ['speed_2', 0x0A],
    ['speed_3', 0x06],
    ['speed_4', 0x09],
    ['speed_5', 0x02],
    ['reverse', 0x0C],
    ['timer_1h', 0x01],
    ['timer_4h', 0x04],
    ['timer_8h', 0x08],
]);

const pressButton = {
    key: [property],
    convertSet: async (_entity, _key, value, meta) => {
        if (value === null || typeof value !== 'object' || Array.isArray(value)) {
            throw new Error('Expected press_button to contain controller_id and action');
        }

        const {controller_id: id, action: name} = value;
        const controllerId = typeof id === 'string' && /^0x[0-9a-f]{1,4}$/i.test(id) ? Number(id) : id;
        if (!Number.isInteger(controllerId) || controllerId < 0 || controllerId > 0xFFFF) {
            throw new Error('controller_id must be a 16-bit integer or a hex string such as "0x8473"');
        }

        const action = actions.get(name);
        if (action === undefined) {
            throw new Error(`Unknown fan action: ${name}`);
        }

        const endpoint = meta.device.getEndpoint(endpointId);
        if (!endpoint) {
            throw new Error(`Breesp fan endpoint ${endpointId} is missing`);
        }

        await endpoint.command(clusterName, 'pressButton', {controllerId, action}, {disableDefaultResponse: false});
    },
};

export default {
    fingerprint: [{manufacturerName: 'breesp', modelID: 'BreespFanV2'}],
    model: 'BreespFanV2',
    vendor: 'breesp',
    description: '433.92 MHz ceiling fan bridge',
    extend: [deviceAddCustomCluster(clusterName, cluster)],
    fromZigbee: [],
    toZigbee: [pressButton],
    exposes: [
        composite(property, property, access.SET)
            .withLabel('Press fan button')
            .withFeature(text('controller_id', access.SET).withDescription('RF controller ID, for example 0x8473'))
            .withFeature(exposeEnum('action', access.SET, [...actions.keys()])),
    ],
};
