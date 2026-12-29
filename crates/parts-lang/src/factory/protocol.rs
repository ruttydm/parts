//! parts.factory/v1 is a UTF-8 TOML document. All prices are EUR. Only local
//! estimates are evaluated. Provider and routing fields never trigger a request.
//!
//! ```toml
//! schema = "parts.factory/v1"
//! region = "EU"
//! provider = "offline"
//! quantities = [1, 100]
//! [vendor]
//! name = "Workshop"
//! [vendor.hourly_rates_eur]
//! cnc_3_axis = 65.0
//! [diymapper_sku_eur]
//! "din912/m4x12" = 0.13
//! [quote]
//! assembly = "Mount"
//! quantity = 100
//! abundance_route = "regional/eu"
//! ```
#![forbid(unsafe_code)]
use super::FabProcess;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const FACTORY_SCHEMA: &str = "parts.factory/v1";
pub const DEFAULT_QUANTITIES: [u32; 5] = [1, 10, 100, 1000, 10000];

/// A local or regional rate card. Omitted rates use the process defaults.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct VendorProfile {
    pub name: String,
    pub hourly_rates_eur: BTreeMap<FabProcess, f64>,
    pub setup_multiplier: f64,
    pub material_multiplier: f64,
    pub hours_per_day: f64,
    pub transit_days: u32,
}

impl Default for VendorProfile {
    fn default() -> Self {
        Self {
            name: "Local workshop".into(),
            hourly_rates_eur: BTreeMap::new(),
            setup_multiplier: 1.0,
            material_multiplier: 1.0,
            hours_per_day: 8.0,
            transit_days: 0,
        }
    }
}

/// Optional RFQ envelope for exchanging an assembly reference and batch size.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FulfillmentQuoteRequest {
    pub assembly: String,
    pub quantity: u32,
    pub abundance_route: Option<String>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct FactoryConfig {
    pub schema: String,
    pub region: String,
    pub provider: String,
    pub quantities: Vec<u32>,
    pub vendor: VendorProfile,
    pub diymapper_sku_eur: BTreeMap<String, f64>,
    pub quote: Option<FulfillmentQuoteRequest>,
}

impl Default for FactoryConfig {
    fn default() -> Self {
        Self {
            schema: FACTORY_SCHEMA.into(),
            region: "EU".into(),
            provider: "offline".into(),
            quantities: DEFAULT_QUANTITIES.to_vec(),
            vendor: VendorProfile::default(),
            diymapper_sku_eur: BTreeMap::new(),
            quote: None,
        }
    }
}

impl FactoryConfig {
    pub fn validate(&self) -> Result<(), String> {
        if self.schema != FACTORY_SCHEMA {
            return Err(format!("unsupported factory schema '{}'", self.schema));
        }
        let v = &self.vendor;
        if [&self.region, &self.provider, &v.name]
            .iter()
            .any(|s| s.trim().is_empty())
        {
            return Err("region, provider and vendor name must be nonempty".into());
        }
        if self.quantities.is_empty() || self.quantities.contains(&0) {
            return Err("expected positive batch quantities".into());
        }
        if [v.setup_multiplier, v.material_multiplier, v.hours_per_day]
            .iter()
            .chain(v.hourly_rates_eur.values())
            .any(|x| !x.is_finite() || *x <= 0.0)
            || v.hours_per_day > 24.0
        {
            return Err("expected positive finite rates and 0 < hours_per_day <= 24".into());
        }
        if self
            .diymapper_sku_eur
            .iter()
            .any(|(sku, p)| sku.trim().is_empty() || !p.is_finite() || *p < 0.0)
        {
            return Err("expected a SKU and nonnegative finite EUR price".into());
        }
        if let Some(q) = &self.quote
            && (q.quantity == 0
                || q.assembly.trim().is_empty()
                || q.abundance_route
                    .as_ref()
                    .is_some_and(|s| s.trim().is_empty()))
        {
            return Err("invalid fulfillment quote request".into());
        }
        Ok(())
    }
}

pub fn parse_factory_toml(source: &str) -> Result<FactoryConfig, String> {
    let config: FactoryConfig = toml_edit::de::from_str(source).map_err(|e| e.to_string())?;
    config.validate()?;
    Ok(config)
}

pub fn export_factory_manifest_toml(config: &FactoryConfig) -> Result<String, String> {
    config.validate()?;
    toml_edit::ser::to_string_pretty(config).map_err(|e| e.to_string())
}
