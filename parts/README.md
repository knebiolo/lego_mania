# Parts data

- `inventory.csv`: parts owned. One row per part, color, and condition.
- `procurement.csv`: parts to buy. One row per part, color, condition, and subsystem.
- `bills_of_materials/<subsystem>.csv`: parts one subsystem needs, using the [template](../templates/bill_of_materials.csv).

`inventory.csv` contains only a header until owned parts are counted. Use UTF-8, commas, and double quotes around any value containing a comma.

## Identifiers

These are three different identifiers. Never copy a value from one column to another because they look alike.

| Column | Identifies | Includes color? |
| --- | --- | --- |
| `lego_design_id` | LEGO's number for a part shape, often moulded into the part | No |
| `lego_element_id` | LEGO's number for a shape in a specific color, as listed in set instructions | Yes |
| `bricklink_part_id` | BrickLink's catalog number, which can differ from the design ID and can include letters | No |

Leave an unknown identifier blank and explain it in `notes`. Treat identifiers as text: spreadsheet programs can strip leading zeros or convert values to dates.

## Fields

| Column | Files | Definition |
| --- | --- | --- |
| `description` | All | Part name, preferably the BrickLink catalog name |
| `color` | All | BrickLink color name; LEGO and LDraw use different names and codes |
| `quantity_owned` | Inventory, procurement | Total owned in this color and condition |
| `quantity_allocated` | Inventory, procurement | Number of owned parts reserved: across all subsystems in inventory, for this subsystem in procurement |
| `quantity_required` | All | Number needed: across all subsystems in inventory, for one subsystem elsewhere |
| `condition` | Inventory, procurement | `new`, `used`, or `damaged`; in procurement, the condition to buy |
| `subsystem` | All | Directory name under `models/`, such as `transmission` or `locomotion/klann`; in inventory, separate several with `;` |
| `notes` | All | Substitutions, unverified identifiers, and other remarks |
| `quantity_to_order` | Procurement | `quantity_required - quantity_allocated`, but not less than 0 |
| `supplier` | Procurement | Intended or actual source |
| `order_status` | Procurement | `needed`, `ordered`, or `received` |
| `ldraw_part_file` | Bill of materials | LDraw filename used in the model, for tracing a row to the CAD file |

Quantities are whole numbers. In inventory, `quantity_allocated` must not exceed `quantity_owned`, and damaged parts must not be allocated. When an order is received, update `inventory.csv`.

## General stock

The owner has an effectively unlimited supply of these parts, so they are not counted in `inventory.csv` or listed for purchase:

- Straight and angled liftarms, and Technic frames
- Axles and axle connectors
- Friction and frictionless pins
- Bushes and half bushes

Bills of materials must still list them, with verified identifiers. Check availability before relying on an unusual type, length, or color. Motors and hubs are not general stock: record each model in `inventory.csv`.
