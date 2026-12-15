import {Zcl} from 'zigbee-herdsman';
import {access, composite, enum as exposeEnum, list, text} from 'zigbee-herdsman-converters/lib/exposes';
import {deviceAddCustomCluster} from 'zigbee-herdsman-converters/lib/modernExtend';

const clusterName = 'breespFan';
const endpointId = 1;
const property = 'press_button';
const controllerLimit = 16;

const cluster = {
    name: clusterName,
    ID: 0xFC00,
    attributes: {
        controllerIds: {name: 'controllerIds', ID: 0x0000, type: Zcl.DataType.OCTET_STR},
    },
    commands: {
        pressButton: {
            name: 'pressButton',
            ID: 0x00,
            parameters: [
                {name: 'controllerId', type: Zcl.DataType.UINT16},
                {name: 'action', type: Zcl.DataType.UINT8},
            ],
        },
        addController: {
            name: 'addController',
            ID: 0x01,
            parameters: [{name: 'controllerId', type: Zcl.DataType.UINT16}],
        },
        removeController: {
            name: 'removeController',
            ID: 0x02,
            parameters: [{name: 'controllerId', type: Zcl.DataType.UINT16}],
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

function parseControllerId(id) {
    const controllerId = typeof id === 'string' && /^0x[0-9a-f]{1,4}$/i.test(id) ? Number(id) : id;
    if (!Number.isInteger(controllerId) || controllerId < 0 || controllerId > 0xFFFF) {
        throw new Error('controller_id must be a 16-bit integer or a hex string such as "0x8473"');
    }
    return controllerId;
}

function fanEndpoint(device) {
    const endpoint = device.getEndpoint(endpointId);
    if (!endpoint) {
        throw new Error(`Breesp fan endpoint ${endpointId} is missing`);
    }
    return endpoint;
}

const pressButton = {
    key: [property],
    convertSet: async (_entity, _key, value, meta) => {
        if (value === null || typeof value !== 'object' || Array.isArray(value)) {
            throw new Error('Expected press_button to contain controller_id and action');
        }

        const {controller_id: id, action: name} = value;
        const controllerId = parseControllerId(id);

        const action = actions.get(name);
        if (action === undefined) {
            throw new Error(`Unknown fan action: ${name}`);
        }

        await fanEndpoint(meta.device).command(clusterName, 'pressButton', {controllerId, action}, {disableDefaultResponse: false});
    },
};

const controllerList = {
    cluster: clusterName,
    type: ['readResponse', 'attributeReport'],
    convert: (_model, message) => {
        const value = message.data.controllerIds;
        if (!Buffer.isBuffer(value) || value.length !== 1 + 2 * controllerLimit || value[0] > controllerLimit) {
            return;
        }
        return {
            controller_ids: Array.from({length: value[0]}, (_, index) =>
                `0x${value.readUInt16LE(1 + 2 * index).toString(16).toUpperCase().padStart(4, '0')}`,
            ),
        };
    },
};

const readControllers = {
    key: ['controller_ids'],
    convertGet: async (_entity, _key, meta) => {
        await fanEndpoint(meta.device).read(clusterName, ['controllerIds']);
    },
};

const changeController = {
    key: ['add_controller', 'remove_controller'],
    convertSet: async (_entity, key, value, meta) => {
        const controllerId = parseControllerId(value);
        const command = key === 'add_controller' ? 'addController' : 'removeController';
        const endpoint = fanEndpoint(meta.device);
        await endpoint.command(clusterName, command, {controllerId}, {disableDefaultResponse: false});
        await endpoint.read(clusterName, ['controllerIds']);
    },
};

export default {
    fingerprint: [{manufacturerName: 'breesp', modelID: 'BreespFanV2'}],
    model: 'BreespFanV2',
    vendor: 'breesp',
    description: '433.92 MHz ceiling fan bridge',
    extend: [deviceAddCustomCluster(clusterName, cluster)],
    fromZigbee: [controllerList],
    toZigbee: [pressButton, readControllers, changeController],
    exposes: [
        composite(property, property, access.SET)
            .withLabel('Press fan button')
            .withFeature(text('controller_id', access.SET).withDescription('RF controller ID, for example 0x8473'))
            .withFeature(exposeEnum('action', access.SET, [...actions.keys()])),
        text('add_controller', access.SET).withDescription('Save a controller ID, for example 0x8473'),
        text('remove_controller', access.SET).withDescription('Remove a saved controller ID'),
        list('controller_ids', access.STATE_GET, text('controller_id', access.STATE))
            .withLabel('Saved controllers')
            .withDescription('Controller IDs stored on the bridge')
            .withLengthMax(controllerLimit),
    ],
};
